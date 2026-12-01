//! ROS bag 转换工具：图形界面 + 命令行（通用 .msg 解析，不依赖 ROS）。

mod bag;
mod csvout;
mod decode;
mod decompress;
mod dump;
mod gui;
mod msgdef;

use std::collections::HashSet;
use std::path::{Path, PathBuf};
use std::sync::atomic::AtomicBool;
use std::sync::Arc;

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    if args.is_empty() || args.iter().any(|arg| arg == "--gui" || arg == "-g") {
        let initial = find_arg(&args, &["--bag", "-b"]);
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

fn run_cli(args: Vec<String>) -> Result<(), String> {
    let cli = parse_args(args)?;
    let stop = Arc::new(AtomicBool::new(false));

    if cli.list {
        let result = dump::scan(&cli.bag, &stop, &mut |_| {})?;
        println!("{:<52} {:<34} count", "topic", "type");
        for topic in &result.topics {
            println!("{:<52} {:<34} {}", topic.topic, topic.msg_type, topic.count);
        }
        println!(
            "共 {} 个 topic，{} 条消息",
            result.topics.len(),
            result.total_messages
        );
        return Ok(());
    }

    let topic = cli
        .topic
        .ok_or_else(|| "缺少 --topic（或用 --list）".to_string())?;
    let out = cli
        .out
        .clone()
        .unwrap_or_else(|| default_csv(&cli.bag, &topic));
    let opts = dump::DumpOptions {
        bag: cli.bag.clone(),
        topic: topic.clone(),
        out: out.clone(),
        max_msgs: cli.max_msgs,
        drop_blank: cli.drop_blank,
        selected: cli.fields,
        start: cli.start,
        end: cli.end,
        stop,
    };
    let summary = dump::dump(&opts, &mut |_| {})?;
    println!("topic      : {}", summary.topic);
    println!("类型       : {}", summary.msg_type);
    println!("消息数     : {}", summary.messages);
    println!(
        "列数       : {}（过滤 {}）",
        summary.columns, summary.dropped
    );
    if summary.misaligned > 0 {
        println!("长度不匹配 : {}", summary.misaligned);
    }
    if summary.cancelled {
        println!("状态       : 已取消");
    }
    println!("输出       : {}", summary.out_path.display());
    Ok(())
}

struct Cli {
    bag: PathBuf,
    out: Option<PathBuf>,
    topic: Option<String>,
    list: bool,
    max_msgs: Option<u64>,
    drop_blank: bool,
    fields: Option<HashSet<String>>,
    start: Option<f64>,
    end: Option<f64>,
}

fn parse_args(args: Vec<String>) -> Result<Cli, String> {
    let mut bag = None;
    let mut out = None;
    let mut topic = None;
    let mut list = false;
    let mut max_msgs = None;
    let mut drop_blank = false;
    let mut fields = None;
    let mut start = None;
    let mut end = None;

    let mut iter = args.into_iter();
    while let Some(arg) = iter.next() {
        let (key, inline) = match arg.split_once('=') {
            Some((key, value)) => (key.to_string(), Some(value.to_string())),
            None => (arg.clone(), None),
        };
        let mut value = || -> Result<String, String> {
            inline
                .clone()
                .or_else(|| iter.next())
                .ok_or_else(|| format!("参数 {key} 缺少取值"))
        };
        match key.as_str() {
            "-b" | "--bag" => bag = Some(PathBuf::from(value()?)),
            "-o" | "--out" => out = Some(PathBuf::from(value()?)),
            "-t" | "--topic" => topic = Some(value()?),
            "--list" => list = true,
            "--max-msgs" => {
                let raw = value()?;
                max_msgs = Some(
                    raw.parse::<u64>()
                        .map_err(|_| format!("无效的 --max-msgs: {raw}"))?,
                );
            }
            "--drop-blank" => drop_blank = true,
            "--fields" => {
                fields = Some(
                    value()?
                        .split(',')
                        .map(|item| item.trim().to_string())
                        .filter(|item| !item.is_empty())
                        .collect(),
                );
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
    Ok(Cli {
        bag,
        out,
        topic,
        list,
        max_msgs,
        drop_blank,
        fields,
        start,
        end,
    })
}

fn default_csv(bag: &Path, topic: &str) -> PathBuf {
    let stem = bag
        .file_stem()
        .map(|s| s.to_string_lossy().into_owned())
        .unwrap_or_else(|| "bag".to_string());
    let tail = topic
        .trim_end_matches('/')
        .rsplit('/')
        .next()
        .unwrap_or("topic");
    bag.parent()
        .unwrap_or_else(|| Path::new("."))
        .join(format!("{stem}_{tail}.csv"))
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

fn print_usage() {
    println!(
        r#"ROS bag 转换工具

用法:
  rust_bag_export                         打开图形界面
  rust_bag_export --gui [--bag x.bag]     图形界面，可预填 bag
  rust_bag_export --bag x.bag --list      列出 topic
  rust_bag_export --bag x.bag --topic /foo --out foo.csv
                                          topic -> CSV

选项:
  -b, --bag <path>        输入 bag
  -t, --topic <name>      要导出的 topic
  -o, --out <file.csv>    输出文件，默认 <bag目录>/<bag名>_<topic>.csv
      --max-msgs <N>      最多导出 N 条
      --drop-blank        不输出全为 0 / 空的属性
      --fields a.b,c.d    只导出指定字段
      --start <sec>       相对 bag 第一条消息的起始时间
      --end <sec>         结束时间
      --list              列出 topic 和消息数
  -h, --help"#
    );
}
