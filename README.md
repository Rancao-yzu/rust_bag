# rust_bag_export

LGU / SGU ROS bag 导出工具，带 **egui 图形界面**和命令行模式。
不依赖 ROS，也不依赖 Python。

## 环境

使用系统全局 Rust，不再自带工具链：

```bash
rustc --version    # 已验证 1.95.0
cargo --version
```

依赖：

```text
bzip2      读 bz2 压缩的 bag chunk
lz4_flex   读 lz4(frame) 压缩的 bag chunk
eframe     egui 图形界面
```

首次 `cargo build` 会把 crates 下载到系统 `~/.cargo`（Rust 缓存，和 C++ 无关）。

界面运行需要桌面环境（X11 / Wayland + OpenGL）。文件选择框调用系统的
`zenity`；没有 zenity 时可以直接在输入框里粘贴路径。界面会自动加载
系统中文字体（DroidSansFallback / Noto CJK）。

## 编译

```bash
./build.sh
# 等价于
cargo build --release
```

产物：

```text
target/release/rust_bag_export
```

## 图形界面

```bash
./target/release/rust_bag_export
# 或者直接带上 bag / 输出目录，启动后自动扫描
./target/release/rust_bag_export --gui \
  --bag ~/桌面/test_rviz_bag/90/corner_radar_net_xxx.bag \
  --out /tmp/out_xxx
```

界面结构：

1. **bag 文件**：浏览 / 扫描；
2. **Topic**：扫描后列出所有 LGU / SGU topic（类型、雷达号、帧数），可勾选；
3. **输出列**：LGU 帧、SGU 目标、LGU 点云三组列，可逐列勾选；
4. **导出**：雷达过滤、时间范围、最多帧数、输出目录、是否导出点云；
   - 后台线程导出，进度条 + 实时帧数；
   - 可取消；
   - 完成后显示统计和输出文件，可一键打开输出目录；
   - 底部日志。

默认输出目录是 bag 所在目录下的 `out_<bag文件名>`。

## 命令行

```bash
# 看 bag 里有哪些 topic
./target/release/rust_bag_export --bag xxx.bag --list

# 导出所有雷达的 LGU 帧 + SGU 目标
./target/release/rust_bag_export --bag xxx.bag --out out_xxx

# 只导出 R1，并带点云
./target/release/rust_bag_export --bag xxx.bag --out out_r1 --radar 1 --points

# 只导出 10~20 秒
./target/release/rust_bag_export --bag xxx.bag --out out_seg --start 10 --end 20

# 只看前 5 帧
./target/release/rust_bag_export --bag xxx.bag --out out_test --radar 1 --max-frames 5
```

| 参数 | 说明 |
|---|---|
| `-b, --bag <path>` | 输入 bag |
| `-o, --out <dir>` | 输出目录，默认 `out_<bag文件名>` |
| `--radar <N[,M]>` | 只导出指定雷达 |
| `--start <sec>` / `--end <sec>` | 相对 bag 第一条消息的时间窗 |
| `--topics lgu\|sgu\|all` | 默认 all |
| `--max-frames <N>` | 每颗雷达每类最多 N 帧 |
| `--points` | 额外输出 `lgu_points.csv` |
| `--invert-azimuth 0\|1` | 点云方位角符号，默认 1 |
| `--list` | 只列 topic 和消息数 |
| `--gui` | 强制图形界面 |

## 输出

### lgu_frames.csv

每帧一行，43 列：

```text
topic, radar, time, frame_id, protocol(new/old), dot_total, dot_count, sgu_num,
head, is_car_spd_oor,
speed, yaw_rate, lat_accel, long_accel, gear, steer_angle,
yaw_rate_sign, turn_left, turn_right,
wheel_fl, wheel_fr, wheel_rl, wheel_rr, raw_len,
calib_coef, calib_azi, calib_ele,
bld_delete_num, bld_flag, bld_percent, bld_score,
adas_bsd .. adas_user_define   (12 个 ADAS 使能位)
```

### sgu_objects.csv

每个目标一行，34 列。新协议来自 `sgu_data_N`，老协议来自 LGU 内嵌目标：

```text
topic, radar, time, frame_id, obj_index,
obj_unq_id, obj_id, obj_type, dyn, refer_pt, life_cycle,
dist_x, dist_y, dist_z, length, width, height, yaw_deg,
vel_x, vel_y, vel_abs_x, vel_abs_y, exist_prob,
ttc, ddci, history_mov_dist,
bsd, lca, dow, rcw, rcta, rctb, fcta, fctb
```

老协议没有 `obj_unq_id` / `dist_z` / `height` / `exist_prob`，填 0。

### lgu_points.csv（`--points`）

```text
topic, radar, time, frame_id, point_index,
dist, vel, ang_azi, ang_ele,
power, snr, rcs, idx_loc_peer, theta_qly, phi_qly, dv_qly, is_azi_amb,
x, y, z
```

`x/y/z` 是**雷达局部坐标**，和 Python 版 `dots_to_local_xyz` 一致：

```text
az = sign * angAzi
el = sign * angEle
x = dist * cos(az)
y = dist * sin(az)
z = dist * sin(el)
```

`sign = -1`（`--invert-azimuth 1`，默认）或 `+1`。没有叠加安装角/偏移。

## 时间语义

`time` 是相对 **bag 第一条消息** 的秒数。

## 支持范围

- ROS1 bag v2.0（`#ROSBAG V2.0`）
- chunk 压缩：`none` / `bz2` / `lz4(frame)`
- `arbe_msgs/wfAutosarData`
  - 新 2E44LC：132B 固定头
  - 老 BYD：728B 固定头（含 16 个内嵌目标）
- `arbe_msgs/wfSguRawData`（2E44LC 目标，187B/条）

不支持 ROS2 的 sqlite3 bag。

## 验证

和 Python 版解码器逐字段对比过：

| 数据 | 范围 | 结果 |
|---|---|---|
| 新 2E44LC bag | R1 前 5 帧 LGU + SGU + 20 个点 | 全部一致（≤2e-3） |
| 老 728B bag | R3 前 3 帧 LGU + 内嵌目标 | 全部一致（≤2e-3） |
| bz2 / lz4 | 合成压缩 chunk | 解压后结果一致 |

界面导出也实际跑过整包：8684 帧 LGU、8616 帧 SGU、198421 个目标，无解码错误。

性能（2.7 GB，61763 条消息，3508 个 chunk）：

```text
LGU + SGU 全量：约 2.6 s   35 MB CSV
R1 点云全量：   约 3.7 s   81 MB CSV
```

## 目录

```text
rust_bag/
├── Cargo.toml / Cargo.lock
├── build.sh              release 编译
├── README.md
├── src/
│   ├── main.rs           CLI / 启动 GUI
│   ├── gui.rs            egui 界面
│   ├── export.rs         扫描、导出、输出列定义
│   ├── bag.rs            ROS bag v2 顺序读取
│   ├── decompress.rs     none / bz2 / lz4
│   ├── rosmsg.rs         wfAutosarData / wfSguRawData 外层
│   ├── lgu.rs            LGU 132B / 728B
│   ├── sgu.rs            SGU 187B
│   └── csvout.rs         CSV 输出
└── target/               编译产物
```
