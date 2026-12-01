//! LGU / SGU bag 导出工具。
//!
//! 不带参数或 `--gui` 打开图形界面；带 `--bag` 时按命令行导出。

mod bag;
mod csvout;
mod decompress;
mod export;
mod gui;
mod lgu;
mod rosmsg;
mod sgu;

use std::collections::{HashMap, HashSet};
use std::path::{Path, PathBuf};
use std::time::Instant;

use export::{Kind, Options};

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    if args.is_empty() || args.iter().any(|arg| arg == "--gui" || arg == "-g") {
        let initial = find_bag_arg(&args);
        let initial_out = find_arg(&args, &["--out", "-o"]);
        if let Err(err) = gui::run(initial, initial_out) {
            eprintln!("错误: {err}");
            std::process::exit(1);
        }
        return;
    }
    if let Err(err) = run_cli(args) {
        eprintln!("错误: {err}");
        std::process::exit(1);
    }
}

fn find_bag_arg(args: &[String]) -> Option<String> {
    find_arg(args, &["--bag", "-b"])
}

fn find_arg(args: &[String], names: &[&str]) -> Option<String> {
    let mut iter = args.iter();
    while let Some(arg) = iter.next() {
        if names.contains(&arg.as_str()) {
            return iter.next().cloned();
        }
        for name in names {
            if let Some(value) = arg.strip_prefix(&format!("{name}=")) {
                return Some(value.to_string());
            }
        }
    }
    None
}

fn run_cli(args: Vec<String>) -> Result<(), String> {
    let started = Instant::now();
    let cli = parse_args(args)?;
    if cli.list {
        return list_topics(&cli.bag, started);
    }

    let mut opts = Options::new(cli.bag.clone(), cli.out.clone());
    opts.radars = cli.radars;
    opts.start = cli.start;
    opts.end = cli.end;
    opts.want_lgu = cli.want_lgu;
    opts.want_sgu = cli.want_sgu;
    opts.points = cli.points && cli.want_lgu;
    opts.max_frames = cli.max_frames;
    opts.invert_azimuth = cli.invert_azimuth;

    let summary = export::run(&opts, &mut |_| {})?;

    println!("bag          : {}", cli.bag.display());
    println!("输出目录     : {}", cli.out.display());
    println!(
        "扫描         : {} 条消息 / {} 个 chunk（压缩 {}）",
        summary.messages, summary.chunks, summary.compressed_chunks
    );
    for ((kind, radar), frames) in &summary.per_radar {
        println!(
            "  {:<3} R{}: {} 帧",
            match kind {
                Kind::Lgu => "LGU",
                Kind::Sgu => "SGU",
            },
            radar,
            frames
        );
    }
    println!("LGU 帧       : {}", summary.lgu_frames);
    println!(
        "SGU 帧/目标  : {} / {}",
        summary.sgu_frames, summary.sgu_objects
    );
    if summary.old_objects > 0 {
        println!("老协议内嵌目标: {}", summary.old_objects);
    }
    if opts.points {
        println!("点云行       : {}", summary.point_rows);
    }
    if summary.decode_errors > 0 {
        println!("解码错误     : {}", summary.decode_errors);
        if let Some(err) = &summary.first_error {
            println!("首个错误     : {err}");
        }
    }
    if summary.cancelled {
        println!("状态         : 已取消");
    }
    println!("耗时         : {:.2} s", started.elapsed().as_secs_f64());
    Ok(())
}

fn list_topics(bag_path: &Path, started: Instant) -> Result<(), String> {
    let mut counts: HashMap<String, (String, u64)> = HashMap::new();
    let stats = bag::for_each_message(bag_path, |msg| {
        let entry = counts
            .entry(msg.topic.to_string())
            .or_insert_with(|| (msg.msg_type.to_string(), 0));
        entry.1 += 1;
        Ok(true)
    })?;

    let mut rows: Vec<_> = counts.into_iter().collect();
    rows.sort_by_key(|row| std::cmp::Reverse(row.1 .1));
    println!("bag   : {}", bag_path.display());
    println!(
        "消息  : {} / chunk {}（压缩 {}）",
        stats.messages, stats.chunks, stats.compressed_chunks
    );
    println!("{:<52} {:<34} count", "topic", "type");
    for (topic, (msg_type, count)) in rows {
        println!("{topic:<52} {msg_type:<34} {count}");
    }
    println!("耗时  : {:.2} s", started.elapsed().as_secs_f64());
    Ok(())
}

// ---------------------------------------------------------------- 参数

struct CliOptions {
    bag: PathBuf,
    out: PathBuf,
    radars: Option<HashSet<u8>>,
    start: Option<f64>,
    end: Option<f64>,
    want_lgu: bool,
    want_sgu: bool,
    points: bool,
    max_frames: Option<u64>,
    list: bool,
    invert_azimuth: bool,
}

fn parse_args(args: Vec<String>) -> Result<CliOptions, String> {
    let mut bag: Option<PathBuf> = None;
    let mut out: Option<PathBuf> = None;
    let mut radars: HashSet<u8> = HashSet::new();
    let mut radar_filter = false;
    let mut start = None;
    let mut end = None;
    let mut want_lgu = true;
    let mut want_sgu = true;
    let mut points = false;
    let mut max_frames = None;
    let mut list = false;
    let mut invert_azimuth = true;

    let mut iter = args.into_iter();
    while let Some(arg) = iter.next() {
        let (key, inline) = match arg.split_once('=') {
            Some((key, value)) => (key.to_string(), Some(value.to_string())),
            None => (arg.clone(), None),
        };
        let mut value = || -> Result<String, String> {
            if let Some(v) = inline.clone() {
                return Ok(v);
            }
            iter.next().ok_or_else(|| format!("参数 {key} 缺少取值"))
        };
        match key.as_str() {
            "-b" | "--bag" => bag = Some(PathBuf::from(value()?)),
            "-o" | "--out" => out = Some(PathBuf::from(value()?)),
            "--radar" => {
                radar_filter = true;
                for part in value()?.split(',') {
                    let rid: u8 = part
                        .trim()
                        .parse()
                        .map_err(|_| format!("无效的雷达编号: {part}"))?;
                    radars.insert(rid);
                }
            }
            "--start" => {
                start = Some(
                    value()?
                        .parse::<f64>()
                        .map_err(|_| "无效的 --start".to_string())?,
                )
            }
            "--end" => {
                end = Some(
                    value()?
                        .parse::<f64>()
                        .map_err(|_| "无效的 --end".to_string())?,
                )
            }
            "--topics" => match value()?.as_str() {
                "lgu" => {
                    want_lgu = true;
                    want_sgu = false;
                }
                "sgu" => {
                    want_lgu = false;
                    want_sgu = true;
                }
                "all" => {
                    want_lgu = true;
                    want_sgu = true;
                }
                other => return Err(format!("--topics 只能是 lgu/sgu/all: {other}")),
            },
            "--max-frames" => {
                max_frames = Some(
                    value()?
                        .parse::<u64>()
                        .map_err(|_| "无效的 --max-frames".to_string())?,
                )
            }
            "--points" => points = true,
            "--list" => list = true,
            "--invert-azimuth" => {
                let raw = value()?;
                invert_azimuth = !matches!(raw.as_str(), "0" | "false" | "no");
            }
            "-h" | "--help" => {
                print_usage();
                std::process::exit(0);
            }
            other => return Err(format!("未知参数: {other}")),
        }
    }

    let bag = bag.ok_or_else(|| "缺少 --bag".to_string())?;
    if !bag.is_file() {
        return Err(format!("bag 不存在: {}", bag.display()));
    }
    let out = out.unwrap_or_else(|| default_out_dir(&bag, list));
    Ok(CliOptions {
        bag,
        out,
        radars: if radar_filter { Some(radars) } else { None },
        start,
        end,
        want_lgu,
        want_sgu,
        points,
        max_frames,
        list,
        invert_azimuth,
    })
}

fn default_out_dir(bag: &Path, list: bool) -> PathBuf {
    if list {
        return PathBuf::from(".");
    }
    let stem = bag
        .file_stem()
        .map(|s| s.to_string_lossy().into_owned())
        .unwrap_or_else(|| "bag".to_string());
    PathBuf::from(format!("out_{stem}"))
}

fn print_usage() {
    println!(
        r#"LGU / SGU bag 导出工具

用法:
  rust_bag_export                         打开图形界面
  rust_bag_export --gui                   打开图形界面
  rust_bag_export --bag <file.bag> [选项]  命令行导出

选项:
  -b, --bag <path>           输入 bag（命令行模式必填）
  -o, --out <dir>            输出目录，默认 out_<bag文件名>
      --radar <N[,M]>        只导出指定雷达，例如 1 或 1,2
      --start <sec>          从 bag 第一条消息起算的起始时间
      --end <sec>            结束时间
      --topics lgu|sgu|all   导出内容，默认 all
      --max-frames <N>       每颗雷达每类最多导出 N 帧
      --points               额外导出 LGU 点云 CSV
      --invert-azimuth 0|1   点云方位角符号，默认 1
      --list                 只列出 topic 和消息数
  -h, --help

输出:
  lgu_frames.csv    每帧 LGU 头、ego、标定、BLD、ADAS 使能
  sgu_objects.csv   每个 SGU 目标一行
  lgu_points.csv    --points 时输出，雷达局部坐标"#
    );
}
