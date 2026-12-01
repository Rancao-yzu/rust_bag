//! 极简 CSV 写出：数值/普通字符串直接写，含逗号引号换行的字段加引号。

use std::io::{self, Write};

pub struct CsvWriter<W: Write> {
    writer: W,
}

impl<W: Write> CsvWriter<W> {
    pub fn new(writer: W) -> Self {
        CsvWriter { writer }
    }

    pub fn write_row<I, S>(&mut self, fields: I) -> io::Result<()>
    where
        I: IntoIterator<Item = S>,
        S: AsRef<str>,
    {
        let mut first = true;
        for field in fields {
            if !first {
                self.writer.write_all(b",")?;
            }
            first = false;
            write_field(&mut self.writer, field.as_ref())?;
        }
        self.writer.write_all(b"\n")
    }

    pub fn flush(&mut self) -> io::Result<()> {
        self.writer.flush()
    }
}

fn write_field(writer: &mut impl Write, value: &str) -> io::Result<()> {
    let needs_quote = value
        .bytes()
        .any(|b| b == b',' || b == b'"' || b == b'\n' || b == b'\r');
    if !needs_quote {
        return writer.write_all(value.as_bytes());
    }
    writer.write_all(b"\"")?;
    for &b in value.as_bytes() {
        if b == b'"' {
            writer.write_all(b"\"\"")?;
        } else {
            writer.write_all(&[b])?;
        }
    }
    writer.write_all(b"\"")
}
