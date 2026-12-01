//! ROS 消息头 + LGU / SGU 外层消息解析。
//!
//! 只解析本工具需要的两种消息：
//!   arbe_msgs/wfAutosarData  -> LGU 点云帧
//!   arbe_msgs/wfSguRawData   -> 2E44LC 目标列表

pub struct Reader<'a> {
    buf: &'a [u8],
    off: usize,
}

impl<'a> Reader<'a> {
    pub fn new(buf: &'a [u8]) -> Self {
        Reader { buf, off: 0 }
    }

    pub fn remaining(&self) -> usize {
        self.buf.len().saturating_sub(self.off)
    }

    fn need(&self, n: usize) -> Result<(), String> {
        if self.off + n > self.buf.len() {
            return Err(format!(
                "消息长度不足: 需要 {} 字节，剩余 {}",
                n,
                self.remaining()
            ));
        }
        Ok(())
    }

    pub fn u8(&mut self) -> Result<u8, String> {
        self.need(1)?;
        let value = self.buf[self.off];
        self.off += 1;
        Ok(value)
    }

    pub fn u16(&mut self) -> Result<u16, String> {
        self.need(2)?;
        let value = u16::from_le_bytes([self.buf[self.off], self.buf[self.off + 1]]);
        self.off += 2;
        Ok(value)
    }

    pub fn u32(&mut self) -> Result<u32, String> {
        self.need(4)?;
        let value = u32::from_le_bytes([
            self.buf[self.off],
            self.buf[self.off + 1],
            self.buf[self.off + 2],
            self.buf[self.off + 3],
        ]);
        self.off += 4;
        Ok(value)
    }

    pub fn string(&mut self) -> Result<String, String> {
        let len = self.u32()? as usize;
        self.need(len)?;
        let text = String::from_utf8_lossy(&self.buf[self.off..self.off + len]).into_owned();
        self.off += len;
        Ok(text)
    }

    pub fn peek_u32(&self) -> Result<u32, String> {
        if self.off + 4 > self.buf.len() {
            return Err("消息长度不足: 读 u32 越界".to_string());
        }
        Ok(u32::from_le_bytes([
            self.buf[self.off],
            self.buf[self.off + 1],
            self.buf[self.off + 2],
            self.buf[self.off + 3],
        ]))
    }

    pub fn bytes(&mut self, len: usize) -> Result<&'a [u8], String> {
        self.need(len)?;
        let slice = &self.buf[self.off..self.off + len];
        self.off += len;
        Ok(slice)
    }

    pub fn array_bytes(&mut self) -> Result<&'a [u8], String> {
        let len = self.u32()? as usize;
        self.bytes(len)
    }

    pub fn skip(&mut self, len: usize) -> Result<(), String> {
        self.need(len)?;
        self.off += len;
        Ok(())
    }
}

// ---------------------------------------------------------------- wfAutosarData

pub struct AutosarMsg {
    pub output: Vec<u8>,
}

const LGU_NEW_FIXED_HEADER: usize = 132;
const DOT_SIZE: usize = 16;

pub fn parse_autosar(raw: &[u8]) -> Result<AutosarMsg, String> {
    let mut r = Reader::new(raw);
    skip_header(&mut r)?;

    let _frame_id = r.u16()?;
    let lgu_num = r.u16()?;
    let peek = r.peek_u32()? as usize;
    if peek == LGU_NEW_FIXED_HEADER + lgu_num as usize * DOT_SIZE {
        return Ok(AutosarMsg {
            output: r.array_bytes()?.to_vec(),
        });
    }

    // 老 728B 头：SGUNum u8 + padding u8 + bytelength u32
    let _sgu_num = r.u8()?;
    let _padding = r.u8()?;
    let _bytelength = r.u32()?;
    // 这两个是变长数组：u32 元素个数 + n 个元素。
    let uint_count = r.u32()? as usize;
    r.skip(uint_count * 4)?;
    let float_count = r.u32()? as usize;
    r.skip(float_count * 4)?;
    Ok(AutosarMsg {
        output: r.array_bytes()?.to_vec(),
    })
}

// ---------------------------------------------------------------- wfSguRawData

pub struct SguRawMsg {
    pub frame_id: u16,
    pub obj_count: usize,
    pub payload: Vec<u8>,
}

pub const SGU_SIZE: usize = 187;

pub fn parse_sgu_raw(raw: &[u8]) -> Result<SguRawMsg, String> {
    let mut r = Reader::new(raw);
    skip_header(&mut r)?;

    let frame_id = r.u16()?;
    let obj_num = r.u16()? as usize;
    let array_num = r.u32()? as usize;
    let mut count = if array_num == 0 {
        obj_num
    } else {
        obj_num.min(array_num)
    };
    let available = r.remaining() / SGU_SIZE;
    count = count.min(available);
    let payload = r.bytes(count * SGU_SIZE)?.to_vec();
    Ok(SguRawMsg {
        frame_id,
        obj_count: count,
        payload,
    })
}

// ---------------------------------------------------------------- std_msgs/Header

fn skip_header(r: &mut Reader<'_>) -> Result<(), String> {
    let _seq = r.u32()?;
    let _secs = r.u32()?;
    let _nsecs = r.u32()?;
    let _frame_id = r.string()?;
    Ok(())
}
