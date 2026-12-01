//! 按 .msg 定义动态反序列化 ROS 消息。

use crate::msgdef::{Arr, Defs, Field};

#[derive(Clone)]
pub enum Value {
    Bool(bool),
    I8(i8),
    U8(u8),
    I16(i16),
    U16(u16),
    I32(i32),
    U32(u32),
    I64(i64),
    U64(u64),
    F32(f32),
    F64(f64),
    Str(String),
    Bytes(Vec<u8>),
    Struct(Vec<(String, Value)>),
    List(Vec<Value>),
}

pub fn deserialize(
    defs: &Defs,
    fields: &[Field],
    buf: &[u8],
    mut off: usize,
) -> Result<(Value, usize), String> {
    let mut items = Vec::with_capacity(fields.len());
    for field in fields {
        let value = read_field(defs, field, buf, &mut off)?;
        items.push((field.name.clone(), value));
    }
    Ok((Value::Struct(items), off))
}

fn read_field(defs: &Defs, field: &Field, buf: &[u8], off: &mut usize) -> Result<Value, String> {
    let name = field.type_name.as_str();
    match name {
        "bool" | "int8" | "uint8" | "int16" | "uint16" | "int32" | "uint32" | "int64"
        | "uint64" | "float32" | "float64" => read_primitive(name, field.arr, buf, off),
        "string" => match field.arr {
            Arr::Scalar => Ok(Value::Str(read_string(buf, off)?)),
            arr => {
                let count = read_count(arr, buf, off)?;
                let mut list = Vec::with_capacity(count);
                for _ in 0..count {
                    list.push(Value::Str(read_string(buf, off)?));
                }
                Ok(Value::List(list))
            }
        },
        "time" | "duration" => {
            let read_one = |off: &mut usize| -> Result<Value, String> {
                let secs = take(buf, off, 4)?;
                let nsecs = take(buf, off, 4)?;
                let (s, n) = if name == "time" {
                    (
                        Value::U32(u32::from_le_bytes(secs.try_into().unwrap())),
                        Value::U32(u32::from_le_bytes(nsecs.try_into().unwrap())),
                    )
                } else {
                    (
                        Value::I32(i32::from_le_bytes(secs.try_into().unwrap())),
                        Value::I32(i32::from_le_bytes(nsecs.try_into().unwrap())),
                    )
                };
                Ok(Value::Struct(vec![
                    ("secs".to_string(), s),
                    ("nsecs".to_string(), n),
                ]))
            };
            match field.arr {
                Arr::Scalar => read_one(off),
                arr => {
                    let count = read_count(arr, buf, off)?;
                    let mut list = Vec::with_capacity(count);
                    for _ in 0..count {
                        list.push(read_one(off)?);
                    }
                    Ok(Value::List(list))
                }
            }
        }
        _ => {
            let fields = defs
                .fields(name)
                .ok_or_else(|| format!("找不到消息定义: {name}"))?;
            match field.arr {
                Arr::Scalar => deserialize(defs, fields, buf, *off).map(|(value, end)| {
                    *off = end;
                    value
                }),
                arr => {
                    let count = read_count(arr, buf, off)?;
                    let mut list = Vec::with_capacity(count);
                    for _ in 0..count {
                        let (value, end) = deserialize(defs, fields, buf, *off)?;
                        *off = end;
                        list.push(value);
                    }
                    Ok(Value::List(list))
                }
            }
        }
    }
}

fn read_primitive(name: &str, arr: Arr, buf: &[u8], off: &mut usize) -> Result<Value, String> {
    let scalar = |off: &mut usize| -> Result<Value, String> {
        Ok(match name {
            "bool" => Value::Bool(take(buf, off, 1)?[0] != 0),
            "int8" => Value::I8(take(buf, off, 1)?[0] as i8),
            "uint8" => Value::U8(take(buf, off, 1)?[0]),
            "int16" => Value::I16(i16::from_le_bytes(take(buf, off, 2)?.try_into().unwrap())),
            "uint16" => Value::U16(u16::from_le_bytes(take(buf, off, 2)?.try_into().unwrap())),
            "int32" => Value::I32(i32::from_le_bytes(take(buf, off, 4)?.try_into().unwrap())),
            "uint32" => Value::U32(u32::from_le_bytes(take(buf, off, 4)?.try_into().unwrap())),
            "int64" => Value::I64(i64::from_le_bytes(take(buf, off, 8)?.try_into().unwrap())),
            "uint64" => Value::U64(u64::from_le_bytes(take(buf, off, 8)?.try_into().unwrap())),
            "float32" => Value::F32(f32::from_le_bytes(take(buf, off, 4)?.try_into().unwrap())),
            "float64" => Value::F64(f64::from_le_bytes(take(buf, off, 8)?.try_into().unwrap())),
            _ => unreachable!(),
        })
    };

    match arr {
        Arr::Scalar => scalar(off),
        arr => {
            let count = read_count(arr, buf, off)?;
            if matches!(name, "int8" | "uint8") {
                Ok(Value::Bytes(take(buf, off, count)?.to_vec()))
            } else {
                let mut list = Vec::with_capacity(count);
                for _ in 0..count {
                    list.push(scalar(off)?);
                }
                Ok(Value::List(list))
            }
        }
    }
}

fn read_count(arr: Arr, buf: &[u8], off: &mut usize) -> Result<usize, String> {
    match arr {
        Arr::Variable => Ok(u32::from_le_bytes(take(buf, off, 4)?.try_into().unwrap()) as usize),
        Arr::Fixed(n) => Ok(n),
        Arr::Scalar => Ok(1),
    }
}

fn read_string(buf: &[u8], off: &mut usize) -> Result<String, String> {
    let len = u32::from_le_bytes(take(buf, off, 4)?.try_into().unwrap()) as usize;
    Ok(String::from_utf8_lossy(take(buf, off, len)?).into_owned())
}

fn take<'a>(buf: &'a [u8], off: &mut usize, len: usize) -> Result<&'a [u8], String> {
    if *off + len > buf.len() {
        return Err(format!("消息长度不足: 偏移 {} 需要 {} 字节", off, len));
    }
    let slice = &buf[*off..*off + len];
    *off += len;
    Ok(slice)
}

// ---------------------------------------------------------------- 展平 / 格式化

pub fn flatten(prefix: &str, value: &Value, out: &mut Vec<(String, Value)>) {
    match value {
        Value::Struct(fields) => {
            for (name, item) in fields {
                let path = if prefix.is_empty() {
                    name.clone()
                } else {
                    format!("{prefix}.{name}")
                };
                flatten(&path, item, out);
            }
        }
        Value::List(items) => {
            for (index, item) in items.iter().enumerate() {
                flatten(&format!("{prefix}[{index}]"), item, out);
            }
        }
        _ => out.push((prefix.to_string(), value.clone())),
    }
}

pub fn is_blank(value: &Value) -> bool {
    match value {
        Value::Bool(v) => !*v,
        Value::I8(v) => *v == 0,
        Value::U8(v) => *v == 0,
        Value::I16(v) => *v == 0,
        Value::U16(v) => *v == 0,
        Value::I32(v) => *v == 0,
        Value::U32(v) => *v == 0,
        Value::I64(v) => *v == 0,
        Value::U64(v) => *v == 0,
        Value::F32(v) => *v == 0.0,
        Value::F64(v) => *v == 0.0,
        Value::Str(v) => v.is_empty(),
        Value::Bytes(v) => v.is_empty(),
        Value::Struct(_) | Value::List(_) => false,
    }
}

pub fn format_value(value: &Value) -> String {
    match value {
        Value::Bool(v) => (if *v { "1" } else { "0" }).to_string(),
        Value::I8(v) => v.to_string(),
        Value::U8(v) => v.to_string(),
        Value::I16(v) => v.to_string(),
        Value::U16(v) => v.to_string(),
        Value::I32(v) => v.to_string(),
        Value::U32(v) => v.to_string(),
        Value::I64(v) => v.to_string(),
        Value::U64(v) => v.to_string(),
        Value::F32(v) => format_float(*v as f64),
        Value::F64(v) => format_float(*v),
        Value::Str(v) => v.clone(),
        Value::Bytes(v) => v.iter().map(|b| format!("{b:02x}")).collect(),
        Value::Struct(_) | Value::List(_) => String::new(),
    }
}

pub fn format_float(value: f64) -> String {
    if value.is_nan() {
        return "nan".to_string();
    }
    if value.is_infinite() {
        return if value > 0.0 { "inf" } else { "-inf" }.to_string();
    }
    let mut text = format!("{value}");
    if !text.contains(['.', 'e', 'E']) {
        text.push_str(".0");
    }
    text
}
