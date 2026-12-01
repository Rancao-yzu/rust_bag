//! 通用 topic 扫描与 CSV 导出（按 bag 内嵌 .msg 定义）。

use std::collections::{HashMap, HashSet};
use std::fs::{self, File};
use std::io::BufWriter;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;

use crate::bag;
use crate::csvout::CsvWriter;
use crate::decode;
use crate::msgdef::{Defs, Field};

pub const CAMERA_TYPES: [&str; 2] = ["sensor_msgs/Image", "sensor_msgs/CompressedImage"];

pub fn is_camera_type(msg_type: &str) -> bool {
    CAMERA_TYPES.contains(&msg_type)
}

#[derive(Clone)]
pub struct TopicInfo {
    pub topic: String,
    pub msg_type: String,
    pub definition: String,
    pub count: u64,
}

pub struct ScanResult {
    pub topics: Vec<TopicInfo>,
    pub total_messages: u64,
}

pub fn scan(
    bag_path: &Path,
    stop: &AtomicBool,
    progress: &mut dyn FnMut(u64),
) -> Result<ScanResult, String> {
    let mut counts: HashMap<String, u64> = HashMap::new();
    let mut total = 0u64;
    let stats = bag::for_each_message(bag_path, |msg| {
        if stop.load(Ordering::Relaxed) {
            return Ok(false);
        }
        total += 1;
        *counts.entry(msg.topic.to_string()).or_insert(0) += 1;
        if total.is_multiple_of(2000) {
            progress(total);
        }
        Ok(true)
    })?;

    let mut topics: HashMap<String, TopicInfo> = HashMap::new();
    for conn in stats.connections {
        if is_camera_type(&conn.msg_type) {
            continue;
        }
        topics.entry(conn.topic.clone()).or_insert(TopicInfo {
            topic: conn.topic,
            msg_type: conn.msg_type,
            definition: conn.definition,
            count: 0,
        });
    }
    for (topic, count) in counts {
        if let Some(info) = topics.get_mut(&topic) {
            info.count = count;
        }
    }
    let mut topics: Vec<TopicInfo> = topics.into_values().collect();
    topics.sort_by(|a, b| a.topic.cmp(&b.topic));
    progress(total);
    Ok(ScanResult {
        topics,
        total_messages: total,
    })
}

#[derive(Clone, Default)]
pub struct DumpProgress {
    pub phase: u8,
    pub matched: u64,
    pub total_matched: u64,
}

pub struct DumpOptions {
    pub bag: PathBuf,
    pub topic: String,
    pub out: PathBuf,
    pub max_msgs: Option<u64>,
    pub drop_blank: bool,
    pub selected: Option<HashSet<String>>,
    pub start: Option<f64>,
    pub end: Option<f64>,
    pub stop: Arc<AtomicBool>,
}

pub struct DumpSummary {
    pub topic: String,
    pub msg_type: String,
    pub messages: u64,
    pub columns: usize,
    pub dropped: usize,
    pub misaligned: u64,
    pub out_path: PathBuf,
    pub cancelled: bool,
}

pub fn dump(
    opts: &DumpOptions,
    progress: &mut dyn FnMut(&DumpProgress),
) -> Result<DumpSummary, String> {
    let mut defs: Option<Defs> = None;
    let mut fields: Option<Vec<Field>> = None;
    let mut msg_type = String::new();
    let mut cols: Vec<String> = Vec::new();
    let mut seen: HashSet<String> = HashSet::new();
    let mut nonblank: HashMap<String, bool> = HashMap::new();
    let mut count = 0u64;
    let mut misaligned = 0u64;
    let mut base_time: Option<f64> = None;
    let mut cancelled = false;

    bag::for_each_message(&opts.bag, |msg| {
        if opts.stop.load(Ordering::Relaxed) {
            cancelled = true;
            return Ok(false);
        }
        let base = *base_time.get_or_insert(msg.time);
        if msg.topic != opts.topic {
            return Ok(true);
        }
        if defs.is_none() {
            msg_type = msg.msg_type.to_string();
            let parsed = Defs::parse(msg.msg_type, msg.definition)?;
            fields = Some(
                parsed
                    .fields(msg.msg_type)
                    .ok_or_else(|| format!("找不到消息定义: {}", msg.msg_type))?
                    .to_vec(),
            );
            defs = Some(parsed);
        }
        let rel = msg.time - base;
        if opts.start.is_some_and(|start| rel < start) || opts.end.is_some_and(|end| rel > end) {
            return Ok(true);
        }

        let defs = defs.as_ref().unwrap();
        let fields = fields.as_ref().unwrap();
        let (value, end) = decode::deserialize(defs, fields, msg.data, 0)?;
        misaligned += (end != msg.data.len()) as u64;
        let mut row = Vec::new();
        decode::flatten("", &value, &mut row);
        for (col, item) in &row {
            if seen.insert(col.clone()) {
                cols.push(col.clone());
                nonblank.insert(col.clone(), false);
            }
            if !decode::is_blank(item) {
                nonblank.insert(col.clone(), true);
            }
        }
        count += 1;
        if count.is_multiple_of(200) {
            progress(&DumpProgress {
                phase: 1,
                matched: count,
                total_matched: 0,
            });
        }
        Ok(opts.max_msgs.is_none_or(|limit| count < limit))
    })?;

    if defs.is_none() {
        return Err(format!("找不到 topic 或没有消息: {}", opts.topic));
    }
    if count == 0 {
        return Err("没有解析到消息".to_string());
    }
    progress(&DumpProgress {
        phase: 1,
        matched: count,
        total_matched: count,
    });

    if let Some(selected) = &opts.selected {
        cols.retain(|col| is_selected(col, selected));
        if cols.is_empty() {
            return Err("选中的字段没有解析到数据".to_string());
        }
    }
    let total_cols = cols.len();
    if opts.drop_blank {
        cols.retain(|col| nonblank.get(col).copied().unwrap_or(false));
    }
    let kept = cols.len();
    cols.push("_bag_time".to_string());

    if let Some(parent) = opts.out.parent() {
        fs::create_dir_all(parent).map_err(|err| format!("创建输出目录失败: {err}"))?;
    }
    let file = File::create(&opts.out).map_err(|err| format!("创建 CSV 失败: {err}"))?;
    let mut writer = CsvWriter::new(BufWriter::with_capacity(1 << 20, file));
    writer
        .write_row(cols.iter().map(|col| col.as_str()))
        .map_err(|err| format!("写 CSV 失败: {err}"))?;

    let mut base_time: Option<f64> = None;
    let mut written = 0u64;
    bag::for_each_message(&opts.bag, |msg| {
        if opts.stop.load(Ordering::Relaxed) {
            cancelled = true;
            return Ok(false);
        }
        let base = *base_time.get_or_insert(msg.time);
        if msg.topic != opts.topic {
            return Ok(true);
        }
        let rel = msg.time - base;
        if opts.start.is_some_and(|start| rel < start) || opts.end.is_some_and(|end| rel > end) {
            return Ok(true);
        }

        let defs = defs.as_ref().unwrap();
        let fields = fields.as_ref().unwrap();
        let (value, _) = decode::deserialize(defs, fields, msg.data, 0)?;
        let mut flat = Vec::new();
        decode::flatten("", &value, &mut flat);
        let map: HashMap<&str, &decode::Value> = flat
            .iter()
            .map(|(name, item)| (name.as_str(), item))
            .collect();
        let mut row: Vec<String> = Vec::with_capacity(cols.len());
        for col in &cols {
            if col == "_bag_time" {
                row.push(decode::format_float(msg.time));
            } else {
                row.push(
                    map.get(col.as_str())
                        .map(|item| decode::format_value(item))
                        .unwrap_or_default(),
                );
            }
        }
        writer
            .write_row(row)
            .map_err(|err| format!("写 CSV 失败: {err}"))?;
        written += 1;
        if written.is_multiple_of(200) {
            progress(&DumpProgress {
                phase: 2,
                matched: written,
                total_matched: count,
            });
        }
        Ok(opts.max_msgs.is_none_or(|limit| written < limit))
    })?;
    writer
        .flush()
        .map_err(|err| format!("刷新 CSV 失败: {err}"))?;

    Ok(DumpSummary {
        topic: opts.topic.clone(),
        msg_type,
        messages: count,
        columns: cols.len(),
        dropped: total_cols.saturating_sub(kept),
        misaligned,
        out_path: opts.out.clone(),
        cancelled,
    })
}

fn is_selected(col: &str, selected: &HashSet<String>) -> bool {
    selected.iter().any(|path| {
        col == path || col.starts_with(&format!("{path}.")) || col.starts_with(&format!("{path}["))
    })
}
