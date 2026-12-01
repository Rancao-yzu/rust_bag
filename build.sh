#!/usr/bin/env bash
# 使用系统全局 Rust 编译（需要 cargo / rustc 在 PATH 中）。
set -e
cd "$(dirname "$0")"
cargo build --release
echo
echo "可执行文件: $(pwd)/target/release/rust_bag_export"
