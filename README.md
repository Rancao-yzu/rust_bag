# rust_bag_export

Rust 版的 [`anlysisi_rosbag`](../anlysisi_rosbag)：把 ROS1 bag 里**任意 topic**
按 bag 内嵌的 `.msg` 定义解析成 CSV，带图形界面。

不依赖 ROS，也不依赖 Python。

## 环境

系统全局 Rust（已验证 1.95.0）：

```bash
cargo --version
```

依赖：`bzip2`、`lz4_flex`（chunk 解压）、`eframe`/`egui`（界面）、`libc`（本地时间）。

## 编译

```bash
./build.sh
# 或
cargo build --release
```

产物：`target/release/rust_bag_export`。

## 图形界面

```bash
./target/release/rust_bag_export
./target/release/rust_bag_export --gui --bag xxx.bag   # 启动后自动读取 topic
```

界面和 Python 版一致，四段式：

1. **bag 文件**：浏览 / 读取 Topic；
2. **Topic**：列出所有非相机 topic（类型、消息数），单选；
3. **输出字段**：按 `.msg` 结构展开成树，可逐字段勾选，支持全选 / 全不选；
4. **输出 / 转换**：
   - 输出 CSV 路径（自动生成，可另存为）；
   - 最多条数（0 = 全部）；
   - 不输出全为 0 / 空 的属性；
   - 后台转换、进度、日志、取消。

文件框调用 `zenity`；没有时可以直接粘贴路径。自动加载系统中文字体。

## 命令行

```bash
# 列出 topic
./target/release/rust_bag_export --bag xxx.bag --list

# 任意 topic -> CSV
./target/release/rust_bag_export --bag xxx.bag \
  --topic /wf/car_id6/parsed2 --out /tmp/veh.csv

# 只要部分字段
./target/release/rust_bag_export --bag xxx.bag --topic /wf/car_id6/parsed2 \
  --out /tmp/veh.csv --fields header.seq,actual_spd

# 前 100 条，去掉全 0 列
./target/release/rust_bag_export --bag xxx.bag --topic /xxx \
  --out /tmp/x.csv --max-msgs 100 --drop-blank
```

| 参数 | 说明 |
|---|---|
| `-b, --bag <path>` | 输入 bag |
| `-t, --topic <name>` | 要导出的 topic |
| `-o, --out <file.csv>` | 输出文件，默认 `<bag目录>/<bag名>_<topic>.csv` |
| `--max-msgs <N>` | 最多导出 N 条 |
| `--drop-blank` | 不输出全为 0 / 空的列 |
| `--fields a.b,c.d` | 只导出指定字段（前缀匹配，`a` 会包含 `a.*`） |
| `--start <sec>` / `--end <sec>` | 相对 bag 第一条消息的时间范围 |
| `--list` | 只列 topic |
| `--gui` | 强制图形界面 |

## 输出规则

- 第一行是列名，嵌套结构用 `a.b`，数组元素用 `a[0].b`；
- 最后一列 `_bag_time` 是消息的绝对 Unix 时间（秒）；
- `uint8[]` / `int8[]` 输出十六进制字符串；
- 相机图像 topic（`sensor_msgs/Image`、`sensor_msgs/CompressedImage`）不列出、不解析；
- 先扫一遍确定列和非空属性，再扫一遍写文件，避免把整包消息留在内存里。

## 验证

和 Python 版 `bag2csv.dump_topic` 逐字节对比过：

| 数据 | 范围 | 结果 |
|---|---|---|
| `VehStatusOutput`（2E44LC bag） | 14829 条，20 列 | 完全一致 |
| `wfSguRawData`（含结构体数组） | 3 条，1732 列 | 完全一致 |
| `wfAutosarData`（含大字节数组） | 3 条 | 完全一致 |
| 字段选择 `header.seq,actual_spd` | 5 条 | 完全一致 |
| 老 BYD bag（728B 协议） | `warning_status`、`lgu_data_3` | 完全一致 |

速度（2.7 GB bag，14829 条、两遍扫描）：

```text
Rust  3.3 s
Python 8.4 s
```

## 实现

```text
src/bag.rs        ROS bag v2.0 顺序读取（connection/chunk/message）
src/decompress.rs none / bz2 / lz4
src/msgdef.rs     拆分 message_definition，构建字段树
src/decode.rs     按定义动态反序列化 + 展平 + 格式化
src/dump.rs       扫描 topic、两遍导出 CSV
src/csvout.rs     CSV 输出
src/gui.rs        egui 界面
src/main.rs       CLI / 启动 GUI
```

约 1900 行 Rust（Python 版约 820 行）。
