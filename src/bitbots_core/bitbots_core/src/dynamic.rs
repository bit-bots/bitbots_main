//! Dynamic (reflection based) message handling for tools: JSON/YAML conversion, schemas for MCAP.

use anyhow::{Result, anyhow};
use prost::Message as _;
use prost_reflect::{DynamicMessage, MessageDescriptor, SerializeOptions};

pub fn descriptor(type_name: &str) -> Result<MessageDescriptor> {
    bitbots_msgs::descriptor_pool()
        .get_message_by_name(type_name)
        .ok_or_else(|| anyhow!("Unknown message type '{type_name}' (see `bb interface list`)"))
}

/// Decodes a protobuf payload into JSON
pub fn to_json(type_name: &str, payload: &[u8]) -> Result<serde_json::Value> {
    let desc = descriptor(type_name)?;
    let msg = DynamicMessage::decode(desc, payload)?;
    let options =
        SerializeOptions::new().skip_default_fields(false).use_proto_field_name(true).stringify_64_bit_integers(false);
    Ok(msg.serialize_with_options(serde_json::value::Serializer, &options)?)
}

/// Encodes a JSON/YAML value (protobuf JSON mapping with proto field names) into a payload
pub fn from_json(type_name: &str, value: serde_json::Value) -> Result<Vec<u8>> {
    let desc = descriptor(type_name)?;
    let msg = DynamicMessage::deserialize(desc, value).map_err(|e| anyhow!("Invalid {type_name}: {e}"))?;
    Ok(msg.encode_to_vec())
}

/// Parses YAML (a superset of JSON) as used on the command line
pub fn parse_yaml(text: &str) -> Result<serde_json::Value> {
    if text.trim().is_empty() {
        return Ok(serde_json::json!({}));
    }
    let yaml: serde_yaml_ng::Value = serde_yaml_ng::from_str(text)?;
    Ok(serde_json::to_value(yaml)?)
}

/// `FileDescriptorSet` with the file defining `type_name` and all its dependencies (MCAP `protobuf` schema)
pub fn schema_data(type_name: &str) -> Result<Vec<u8>> {
    let desc = descriptor(type_name)?;
    let mut files = Vec::new();
    let mut seen = std::collections::HashSet::new();
    fn visit(
        file: prost_reflect::FileDescriptor,
        seen: &mut std::collections::HashSet<String>,
        out: &mut Vec<prost_types::FileDescriptorProto>,
    ) {
        if !seen.insert(file.name().to_string()) {
            return;
        }
        for dep in file.dependencies() {
            visit(dep, seen, out);
        }
        out.push(file.file_descriptor_proto().clone());
    }
    visit(desc.parent_file(), &mut seen, &mut files);
    Ok(prost_types::FileDescriptorSet { file: files }.encode_to_vec())
}

/// Shortens large arrays for display
pub fn truncate_arrays(value: &mut serde_json::Value, max: usize) {
    match value {
        serde_json::Value::Array(items) => {
            if items.len() > max {
                let n = items.len();
                items.truncate(max);
                items.push(serde_json::Value::String(format!("... ({n} items)")));
            }
            for item in items {
                truncate_arrays(item, max);
            }
        }
        serde_json::Value::Object(map) => {
            for v in map.values_mut() {
                truncate_arrays(v, max);
            }
        }
        serde_json::Value::String(s) if s.len() > 200 => {
            let n = s.len();
            s.truncate(64);
            s.push_str(&format!("... ({n} chars)"));
        }
        _ => {}
    }
}

/// Selects a dotted field path (`pose.position.x`, list indices allowed)
pub fn select(value: &serde_json::Value, path: &str) -> Option<serde_json::Value> {
    let mut cur = value;
    for part in path.split('.').filter(|p| !p.is_empty()) {
        cur = match part.parse::<usize>() {
            Ok(i) => cur.get(i)?,
            Err(_) => cur.get(part)?,
        };
    }
    Some(cur.clone())
}

/// Pretty description of a message type (fields with types and comments)
pub fn describe(type_name: &str) -> Result<String> {
    let desc = descriptor(type_name)?;
    let mut out = String::new();
    describe_into(&desc, 0, &mut out);
    Ok(out)
}

fn describe_into(desc: &MessageDescriptor, indent: usize, out: &mut String) {
    use std::fmt::Write;
    for field in desc.fields() {
        let ty = match field.kind() {
            prost_reflect::Kind::Message(m) => m.full_name().to_string(),
            prost_reflect::Kind::Enum(e) => format!("enum {}", e.full_name()),
            other => format!("{other:?}").to_lowercase(),
        };
        let repeated = if field.is_list() { "repeated " } else { "" };
        let _ = writeln!(out, "{:indent$}{repeated}{ty} {}", "", field.name(), indent = indent);
        if let prost_reflect::Kind::Message(m) = field.kind()
            && indent < 12
            && !m.full_name().starts_with("google.")
        {
            describe_into(&m, indent + 2, out);
        }
    }
}

/// JSON template of a message with all (nested) fields set to their defaults (for forms and `bb topic pub`)
pub fn template(type_name: &str) -> Result<serde_json::Value> {
    fn build(desc: &MessageDescriptor, depth: usize) -> serde_json::Value {
        let mut map = serde_json::Map::new();
        for field in desc.fields() {
            let value = if field.is_list() {
                serde_json::Value::Array(Vec::new())
            } else {
                match field.kind() {
                    prost_reflect::Kind::Message(m) if depth < 8 => build(&m, depth + 1),
                    prost_reflect::Kind::Message(_) => serde_json::json!({}),
                    prost_reflect::Kind::Bool => serde_json::json!(false),
                    prost_reflect::Kind::String => serde_json::json!(""),
                    prost_reflect::Kind::Bytes => serde_json::json!(""),
                    prost_reflect::Kind::Enum(e) => serde_json::json!(e.default_value().name()),
                    prost_reflect::Kind::Double | prost_reflect::Kind::Float => serde_json::json!(0.0),
                    _ => serde_json::json!(0),
                }
            };
            map.insert(field.name().to_string(), value);
        }
        serde_json::Value::Object(map)
    }
    Ok(build(&descriptor(type_name)?, 0))
}
