//! 解析 bag 里内嵌的 .msg 定义，构建字段树。

use std::collections::HashMap;

pub const BUILTINS: &[&str] = &[
    "bool", "int8", "uint8", "int16", "uint16", "int32", "uint32", "int64", "uint64", "float32",
    "float64",
];

#[derive(Clone, Copy, PartialEq, Eq)]
pub enum Arr {
    Scalar,
    Fixed(usize),
    Variable,
}

#[derive(Clone)]
pub struct Field {
    pub type_name: String,
    pub name: String,
    pub arr: Arr,
}

#[derive(Default)]
pub struct Defs {
    pub types: HashMap<String, Vec<Field>>,
}

impl Defs {
    pub fn parse(main: &str, text: &str) -> Result<Self, String> {
        let normalized = text.replace("\r\n", "\n");
        let mut sections: Vec<Vec<&str>> = vec![Vec::new()];
        for line in normalized.split('\n') {
            if line.starts_with("==========") {
                sections.push(Vec::new());
            } else {
                sections.last_mut().unwrap().push(line);
            }
        }
        if sections.is_empty() {
            return Err("message_definition 为空".to_string());
        }

        let mut types = HashMap::new();
        types.insert(main.to_string(), parse_fields(&sections[0]));
        for section in sections.iter().skip(1) {
            let lines: Vec<&str> = section
                .iter()
                .copied()
                .filter(|l| !l.trim().is_empty())
                .collect();
            if let Some(first) = lines.first() {
                if let Some(name) = first.trim().strip_prefix("MSG:") {
                    types.insert(name.trim().to_string(), parse_fields(&lines[1..]));
                }
            }
        }
        Ok(Defs { types })
    }

    pub fn fields(&self, type_name: &str) -> Option<&[Field]> {
        self.resolve_name(type_name)
            .and_then(|full| self.types.get(&full))
            .map(|fields| fields.as_slice())
    }

    /// 全名优先，找不到再按末段名匹配。
    pub fn resolve_name(&self, type_name: &str) -> Option<String> {
        if self.types.contains_key(type_name) {
            return Some(type_name.to_string());
        }
        self.types
            .keys()
            .find(|name| name.rsplit('/').next() == Some(type_name))
            .cloned()
    }
}

fn parse_fields(lines: &[&str]) -> Vec<Field> {
    lines.iter().filter_map(|line| parse_field(line)).collect()
}

fn parse_field(line: &str) -> Option<Field> {
    let line = line.split('#').next().unwrap_or("").trim();
    let mut tokens = line.split_whitespace();
    let mut type_name = tokens.next()?.to_string();
    let name = tokens.next()?.to_string();
    if name.contains('=') {
        return None; // 常量行
    }
    let arr = match type_name.strip_suffix(']') {
        Some(rest) => {
            let (base, count) = rest.split_once('[')?;
            let base = base.to_string();
            let arr = match count.trim() {
                "" => Arr::Variable,
                n => Arr::Fixed(n.parse().ok()?),
            };
            type_name = base;
            arr
        }
        None => Arr::Scalar,
    };
    Some(Field {
        type_name,
        name,
        arr,
    })
}

pub fn is_builtin(type_name: &str) -> bool {
    BUILTINS.contains(&type_name) || matches!(type_name, "string" | "time" | "duration")
}

pub fn decl(field: &Field) -> String {
    match field.arr {
        Arr::Scalar => field.type_name.clone(),
        Arr::Fixed(n) => format!("{}[{}]", field.type_name, n),
        Arr::Variable => format!("{}[]", field.type_name),
    }
}

#[derive(Clone)]
pub struct Node {
    pub name: String,
    pub decl: String,
    pub path: String,
    pub children: Option<Vec<Node>>,
}

impl Node {
    pub fn leaf_paths(&self, out: &mut Vec<String>) {
        match &self.children {
            Some(children) => {
                for child in children {
                    child.leaf_paths(out);
                }
            }
            None => out.push(self.path.clone()),
        }
    }
}

pub fn build_tree(defs: &Defs, type_name: &str) -> Result<Vec<Node>, String> {
    build(defs, type_name, "", &mut Vec::new())
        .ok_or_else(|| format!("找不到消息定义: {type_name}"))
}

fn build(defs: &Defs, type_name: &str, prefix: &str, seen: &mut Vec<String>) -> Option<Vec<Node>> {
    let full = defs.resolve_name(type_name)?;
    let fields = defs.types.get(&full)?;
    let mut nodes = Vec::new();
    for field in fields {
        let path = if prefix.is_empty() {
            field.name.clone()
        } else {
            format!("{prefix}.{}", field.name)
        };
        let children = if field.arr == Arr::Scalar && !is_builtin(&field.type_name) {
            match defs.resolve_name(&field.type_name) {
                Some(child) if !seen.contains(&child) => {
                    seen.push(child.clone());
                    let tree = build(defs, &child, &path, seen);
                    seen.pop();
                    tree
                }
                _ => None,
            }
        } else {
            None
        };
        nodes.push(Node {
            name: field.name.clone(),
            decl: decl(field),
            path,
            children,
        });
    }
    Some(nodes)
}
