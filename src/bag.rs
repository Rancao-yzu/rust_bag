//! ROS bag v2.0 顺序读取（纯标准库 + 压缩库，不依赖 ROS）。

use std::collections::HashMap;
use std::fs::File;
use std::io::{BufReader, Read};
use std::path::Path;

use crate::decompress;

const MAGIC: &[u8] = b"#ROSBAG V2.0\n";
const OP_MSG_DATA: u8 = 0x02;
const OP_CHUNK: u8 = 0x05;
const OP_CONNECTION: u8 = 0x07;

#[derive(Clone, Default)]
pub struct Connection {
    pub topic: String,
    pub msg_type: String,
    pub definition: String,
}

pub struct BagMessage<'a> {
    pub topic: &'a str,
    pub msg_type: &'a str,
    pub definition: &'a str,
    pub time: f64,
    pub data: &'a [u8],
}

#[derive(Default)]
pub struct BagStats {
    pub messages: u64,
    pub chunks: u64,
    pub compressed_chunks: u64,
    pub connections: Vec<Connection>,
}

/// 顺序遍历所有消息；回调返回 false 时提前结束。
pub fn for_each_message<F>(path: &Path, mut on_message: F) -> Result<BagStats, String>
where
    F: FnMut(&BagMessage<'_>) -> Result<bool, String>,
{
    let file = File::open(path).map_err(|err| format!("打开 bag 失败: {err}"))?;
    let mut reader = BufReader::with_capacity(8 << 20, file);
    let mut stats = BagStats::default();
    let mut connections: HashMap<u32, Connection> = HashMap::new();

    let mut magic = [0u8; 13];
    reader
        .read_exact(&mut magic)
        .map_err(|err| format!("读取 bag 头失败: {err}"))?;
    if magic != MAGIC {
        return Err(format!("不是 ROS bag v2.0 文件: {}", path.display()));
    }
    let _ = read_record(&mut reader)?;

    while let Some((header, data)) = read_record(&mut reader)? {
        let Some(op) = field(&header, "op").and_then(|raw| raw.first().copied()) else {
            continue;
        };
        match op {
            OP_CHUNK => {
                stats.chunks += 1;
                let mode = text_field(&header, "compression");
                let payload = if mode.is_empty() || mode == "none" {
                    data
                } else {
                    stats.compressed_chunks += 1;
                    decompress::decompress(&mode, &data)?
                };
                if !process_chunk(
                    &payload,
                    &mut connections,
                    &mut stats.messages,
                    &mut on_message,
                )? {
                    break;
                }
            }
            OP_CONNECTION => register(&header, &data, &mut connections),
            OP_MSG_DATA => {
                stats.messages += 1;
                let Some(conn) = connection_of(&header, &connections).cloned() else {
                    continue;
                };
                let time = time_of(&header).unwrap_or(0.0);
                if !on_message(&BagMessage {
                    topic: &conn.topic,
                    msg_type: &conn.msg_type,
                    definition: &conn.definition,
                    time,
                    data: &data,
                })? {
                    break;
                }
            }
            _ => {}
        }
    }

    stats.connections = connections.into_values().collect();
    Ok(stats)
}

fn process_chunk<F>(
    buf: &[u8],
    connections: &mut HashMap<u32, Connection>,
    messages: &mut u64,
    on_message: &mut F,
) -> Result<bool, String>
where
    F: FnMut(&BagMessage<'_>) -> Result<bool, String>,
{
    let mut off = 0usize;
    while off + 4 <= buf.len() {
        let header_len = rd_u32(buf, &mut off) as usize;
        if off + header_len + 4 > buf.len() {
            break;
        }
        let header = parse_kv(&buf[off..off + header_len]);
        off += header_len;
        let data_len = rd_u32(buf, &mut off) as usize;
        if off + data_len > buf.len() {
            break;
        }
        let data = &buf[off..off + data_len];
        off += data_len;

        match field(&header, "op").and_then(|raw| raw.first().copied()) {
            Some(OP_CONNECTION) => register(&header, data, connections),
            Some(OP_MSG_DATA) => {
                *messages += 1;
                let Some(conn) = connection_of(&header, connections) else {
                    continue;
                };
                let time = time_of(&header).unwrap_or(0.0);
                if !on_message(&BagMessage {
                    topic: &conn.topic,
                    msg_type: &conn.msg_type,
                    definition: &conn.definition,
                    time,
                    data,
                })? {
                    return Ok(false);
                }
            }
            _ => {}
        }
    }
    Ok(true)
}

fn register(fields: &[(String, Vec<u8>)], data: &[u8], connections: &mut HashMap<u32, Connection>) {
    let Some(cid) = conn_id(fields) else { return };
    let inner = parse_kv(data);
    connections.entry(cid).or_insert_with(|| Connection {
        topic: text_field(&inner, "topic"),
        msg_type: text_field(&inner, "type"),
        definition: text_field(&inner, "message_definition"),
    });
}

fn connection_of<'a>(
    fields: &[(String, Vec<u8>)],
    connections: &'a HashMap<u32, Connection>,
) -> Option<&'a Connection> {
    connections.get(&conn_id(fields)?)
}

// ---------------------------------------------------------------- 记录解析

type BagRecord = (Vec<(String, Vec<u8>)>, Vec<u8>);

fn read_record<R: Read>(reader: &mut R) -> Result<Option<BagRecord>, String> {
    let mut len = [0u8; 4];
    if !read_exact_or_eof(reader, &mut len)? {
        return Ok(None);
    }
    let mut header = vec![0u8; u32::from_le_bytes(len) as usize];
    reader
        .read_exact(&mut header)
        .map_err(|err| format!("读取记录头失败: {err}"))?;

    if !read_exact_or_eof(reader, &mut len)? {
        return Ok(None);
    }
    let mut data = vec![0u8; u32::from_le_bytes(len) as usize];
    reader
        .read_exact(&mut data)
        .map_err(|err| format!("读取记录数据失败: {err}"))?;
    Ok(Some((parse_kv(&header), data)))
}

fn read_exact_or_eof<R: Read>(reader: &mut R, buf: &mut [u8]) -> Result<bool, String> {
    let mut done = 0;
    while done < buf.len() {
        match reader.read(&mut buf[done..]) {
            Ok(0) => return Ok(false),
            Ok(n) => done += n,
            Err(err) if err.kind() == std::io::ErrorKind::Interrupted => continue,
            Err(err) => return Err(format!("读取 bag 失败: {err}")),
        }
    }
    Ok(true)
}

fn parse_kv(buf: &[u8]) -> Vec<(String, Vec<u8>)> {
    let mut fields = Vec::new();
    let mut off = 0;
    while off + 4 <= buf.len() {
        let size = u32::from_le_bytes(buf[off..off + 4].try_into().unwrap()) as usize;
        off += 4;
        if size == 0 || off + size > buf.len() {
            break;
        }
        let item = &buf[off..off + size];
        off += size;
        if let Some(pos) = item.iter().position(|&b| b == b'=') {
            fields.push((
                String::from_utf8_lossy(&item[..pos]).into_owned(),
                item[pos + 1..].to_vec(),
            ));
        }
    }
    fields
}

fn field<'a>(fields: &'a [(String, Vec<u8>)], key: &str) -> Option<&'a [u8]> {
    fields
        .iter()
        .find(|(name, _)| name == key)
        .map(|(_, value)| value.as_slice())
}

fn text_field(fields: &[(String, Vec<u8>)], key: &str) -> String {
    field(fields, key)
        .map(|raw| String::from_utf8_lossy(raw).into_owned())
        .unwrap_or_default()
}

fn conn_id(fields: &[(String, Vec<u8>)]) -> Option<u32> {
    let raw = field(fields, "conn")?;
    (raw.len() >= 4).then(|| u32::from_le_bytes(raw[..4].try_into().unwrap()))
}

fn time_of(fields: &[(String, Vec<u8>)]) -> Option<f64> {
    let raw = field(fields, "time")?;
    if raw.len() < 8 {
        return None;
    }
    let secs = u32::from_le_bytes(raw[..4].try_into().unwrap());
    let nsecs = u32::from_le_bytes(raw[4..8].try_into().unwrap());
    Some(secs as f64 + nsecs as f64 * 1e-9)
}

fn rd_u32(buf: &[u8], off: &mut usize) -> u32 {
    let value = u32::from_le_bytes(buf[*off..*off + 4].try_into().unwrap());
    *off += 4;
    value
}
