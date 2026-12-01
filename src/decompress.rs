//! chunk 解压：ROS bag v2 只支持 none / bz2 / lz4(frame)。

use std::io::Read;

pub fn decompress(mode: &str, data: &[u8]) -> Result<Vec<u8>, String> {
    match mode {
        "" | "none" => Ok(data.to_vec()),
        "bz2" => {
            let mut out = Vec::new();
            let mut decoder = bzip2::read::BzDecoder::new(data);
            decoder
                .read_to_end(&mut out)
                .map_err(|err| format!("bz2 解压失败: {err}"))?;
            Ok(out)
        }
        "lz4" => {
            let mut out = Vec::new();
            let mut decoder = lz4_flex::frame::FrameDecoder::new(data);
            decoder
                .read_to_end(&mut out)
                .map_err(|err| format!("lz4 解压失败: {err}"))?;
            Ok(out)
        }
        other => Err(format!("不支持的 chunk 压缩格式: {other}")),
    }
}
