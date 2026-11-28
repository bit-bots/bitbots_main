//! Compiles all `.proto` files of this crate with prost and generates the `Msg`/`Service`/`Action`
//! trait implementations, constants and default constructors from the custom `bitbots.*` options.

use std::{
    collections::BTreeMap,
    env,
    fmt::Write as _,
    fs,
    path::{Path, PathBuf},
    process::Command,
};

use heck::{ToSnakeCase, ToUpperCamelCase};
use prost::Message as _;
use prost_reflect::{DescriptorPool, Kind, MessageDescriptor, Value};

fn collect_protos(dir: &Path, out: &mut Vec<PathBuf>) {
    for entry in fs::read_dir(dir).unwrap() {
        let path = entry.unwrap().path();
        if path.is_dir() {
            collect_protos(&path, out);
        } else if path.extension().is_some_and(|e| e == "proto") {
            out.push(path);
        }
    }
}

/// Finds the directory containing the well-known protobuf types (google/protobuf/*.proto)
fn protobuf_include() -> Option<PathBuf> {
    let candidates = [
        env::var_os("PROTOC_INCLUDE").map(PathBuf::from),
        env::var_os("CONDA_PREFIX").map(|p| PathBuf::from(p).join("include")),
    ];
    candidates.into_iter().flatten().find(|p| p.join("google/protobuf/descriptor.proto").exists())
}

/// Rust path of a message relative to the crate root, following prost's naming
fn rust_path(desc: &MessageDescriptor) -> String {
    let package = desc.package_name();
    let mut parts: Vec<String> = package.split('.').map(|p| p.to_snake_case()).collect();
    // Nested messages live in a module named after the parent message
    let relative = desc.full_name().strip_prefix(&format!("{package}.")).unwrap_or(desc.full_name());
    let names: Vec<&str> = relative.split('.').collect();
    for parent in &names[..names.len() - 1] {
        parts.push(parent.to_snake_case());
    }
    parts.push(names[names.len() - 1].to_upper_camel_case());
    parts.join("::")
}

fn rust_ident(name: &str) -> String {
    let snake = name.to_snake_case();
    match snake.as_str() {
        "type" | "match" | "ref" | "self" | "struct" | "enum" | "fn" | "mod" | "move" | "use" | "where" | "loop"
        | "box" | "final" | "override" | "priv" | "async" | "await" | "dyn" | "abstract" | "become" | "do"
        | "macro" | "try" | "yield" | "virtual" | "unsized" | "typeof" => format!("r#{snake}"),
        _ => snake,
    }
}

fn rust_scalar(proto_type: &str) -> &'static str {
    match proto_type {
        "bool" => "bool",
        "int32" | "sint32" | "sfixed32" => "i32",
        "uint32" | "fixed32" => "u32",
        "int64" | "sint64" | "sfixed64" => "i64",
        "uint64" | "fixed64" => "u64",
        "float" => "f32",
        "double" => "f64",
        "string" => "&'static str",
        _ => "i64",
    }
}

fn rust_literal(value: &str, kind: &Kind) -> Option<String> {
    let v = value.trim();
    Some(match kind {
        Kind::Bool => (v == "true" || v == "1" || v == "True").to_string(),
        Kind::Double | Kind::Float => {
            let f: f64 = v.parse().ok()?;
            format!("{f:?}")
        }
        Kind::String => {
            let s = v.trim_matches(|c| c == '"' || c == '\'');
            format!("{s:?}.to_string()")
        }
        Kind::Int32 | Kind::Sint32 | Kind::Sfixed32 | Kind::Int64 | Kind::Sint64 | Kind::Sfixed64 => {
            v.parse::<i64>().ok()?.to_string()
        }
        Kind::Uint32 | Kind::Fixed32 | Kind::Uint64 | Kind::Fixed64 => v.parse::<u64>().ok()?.to_string(),
        _ => return None,
    })
}

fn extension<'a>(options: &'a prost_reflect::DynamicMessage, name: &str) -> Vec<&'a Value> {
    options
        .extensions()
        .filter(|(ext, _)| ext.full_name() == name)
        .flat_map(|(_, value)| match value {
            Value::List(items) => items.iter().collect::<Vec<_>>(),
            other => vec![other],
        })
        .collect()
}

fn main() {
    let manifest_dir = PathBuf::from(env::var("CARGO_MANIFEST_DIR").unwrap());
    let proto_dir = manifest_dir.join("proto");
    let out_dir = PathBuf::from(env::var("OUT_DIR").unwrap());
    println!("cargo:rerun-if-changed=proto");

    let mut protos = Vec::new();
    collect_protos(&proto_dir, &mut protos);
    protos.sort();

    // Run protoc ourselves to keep custom options (prost drops unknown fields when re-encoding)
    let fds_path = out_dir.join("bitbots_msgs.fds");
    let protoc = env::var_os("PROTOC").unwrap_or_else(|| "protoc".into());
    let mut cmd = Command::new(protoc);
    cmd.arg("--include_imports")
        .arg("--include_source_info")
        .arg(format!("--descriptor_set_out={}", fds_path.display()))
        .arg(format!("-I{}", proto_dir.display()));
    if let Some(include) = protobuf_include() {
        cmd.arg(format!("-I{}", include.display()));
    }
    cmd.args(&protos);
    let status = cmd.status().expect("Failed to run protoc. Run the build inside the pixi environment.");
    assert!(status.success(), "protoc failed");
    let fds_bytes = fs::read(&fds_path).unwrap();

    // Rust types
    let fds = prost_types::FileDescriptorSet::decode(fds_bytes.as_slice()).unwrap();
    let mut config = prost_build::Config::new();
    config.bytes(["."]).include_file("_includes.rs").enable_type_names().type_name_domain(["."], "");
    config.compile_fds(fds).expect("prost codegen failed");

    // Trait implementations
    let pool = DescriptorPool::decode(fds_bytes.as_slice()).unwrap();
    let mut code = String::new();
    let mut services = BTreeMap::new();
    let mut actions = BTreeMap::new();
    for msg in pool.all_messages() {
        let package = msg.package_name();
        if package.starts_with("google.") || msg.is_map_entry() {
            continue;
        }
        let path = rust_path(&msg);
        let options = msg.options();

        // Interface kind of container messages
        if let Some(Value::EnumNumber(kind)) = extension(&options, "bitbots.kind").first() {
            match kind {
                1 => {
                    services.insert(msg.full_name().to_string(), path.clone());
                }
                2 => {
                    actions.insert(msg.full_name().to_string(), path.clone());
                }
                _ => {}
            }
        }

        // Header / timestamp extraction for latency measurements
        let mut stamp = None;
        if let Some(field) = msg.get_field_by_name("header")
            && let Kind::Message(m) = field.kind()
            && m.full_name() == "std_msgs.Header"
            && !field.is_list()
        {
            stamp = Some(
                "self.header.as_ref().and_then(|h| h.stamp.as_ref()).map(|t| i64::from(t.sec) * 1_000_000_000 + i64::from(t.nanosec))"
                    .to_string(),
            );
        } else if let Some(field) = msg.get_field_by_name("timestamp")
            && let Kind::Message(m) = field.kind()
            && m.full_name() == "google.protobuf.Timestamp"
            && !field.is_list()
        {
            stamp = Some("self.timestamp.as_ref().map(|t| t.seconds * 1_000_000_000 + i64::from(t.nanos))".to_string());
        } else if let Some(field) = msg.fields().find(|f| {
            f.is_list()
                && matches!(f.kind(), Kind::Message(ref m) if m.get_field_by_name("timestamp").is_some_and(|t| matches!(t.kind(), Kind::Message(ref tm) if tm.full_name() == "google.protobuf.Timestamp")))
        }) {
            // Containers of stamped elements (e.g. foxglove.FrameTransforms, foxglove.SceneUpdate): first element
            stamp = Some(format!(
                "self.{}.first().and_then(|e| e.timestamp.as_ref()).map(|t| t.seconds * 1_000_000_000 + i64::from(t.nanos))",
                rust_ident(field.name())
            ));
        }

        // Default values from `bitbots.default_value` and fixed size arrays from `bitbots.fixed_len`
        let mut defaults = String::new();
        for field in msg.fields() {
            let field_options = field.options();
            let ident = rust_ident(field.name());
            if let Some(Value::String(value)) = extension(&field_options, "bitbots.default_value").first()
                && !field.is_list()
                && field.containing_oneof().is_none()
                && let Some(lit) = rust_literal(value, &field.kind())
            {
                writeln!(defaults, "        m.{ident} = {lit};").unwrap();
            }
            if let Some(Value::U32(len)) = extension(&field_options, "bitbots.fixed_len").first()
                && field.is_list()
            {
                let zero = match field.kind() {
                    Kind::Double | Kind::Float => Some("0.0"),
                    Kind::Bool => Some("false"),
                    Kind::Message(_) => Some("Default::default()"),
                    Kind::String => Some("String::new()"),
                    Kind::Enum(_) => None,
                    _ => Some("0"),
                };
                if let Some(zero) = zero {
                    writeln!(defaults, "        m.{ident} = vec![{zero}; {len}];").unwrap();
                }
            }
            // Singular message fields are always present (like ROS messages), initialized with their defaults
            if let Kind::Message(m) = field.kind()
                && !field.is_list()
                && !field.is_map()
                && field.containing_oneof().is_none()
            {
                writeln!(defaults, "        m.{ident} = Some(<crate::{} as crate::Msg>::new());", rust_path(&m))
                    .unwrap();
            }
        }

        let _ = writeln!(code, "impl crate::Msg for crate::{path} {{");
        let _ = writeln!(code, "    const TYPE_NAME: &'static str = {:?};", msg.full_name());
        if let Some(stamp) = stamp {
            let _ = writeln!(code, "    #[inline]\n    fn stamp_ns(&self) -> Option<i64> {{ {stamp} }}");
        }
        if !defaults.is_empty() {
            let _ = writeln!(
                code,
                "    fn new() -> Self {{\n        #[allow(unused_mut)]\n        let mut m = Self::default();\n{defaults}        m\n    }}"
            );
        }
        let _ = writeln!(code, "}}");

        // Constants
        let consts = extension(&options, "bitbots.constant");
        if !consts.is_empty() {
            let _ = writeln!(code, "impl crate::{path} {{");
            for c in consts {
                let Value::Message(c) = c else { continue };
                let name = c.get_field_by_name("name").and_then(|v| v.as_str().map(str::to_string)).unwrap_or_default();
                let proto_type =
                    c.get_field_by_name("proto_type").and_then(|v| v.as_str().map(str::to_string)).unwrap_or_default();
                let ty = rust_scalar(&proto_type);
                let value = if c.has_field_by_name("string_value") {
                    format!("{:?}", c.get_field_by_name("string_value").unwrap().as_str().unwrap())
                } else if c.has_field_by_name("double_value") {
                    format!("{:?}", c.get_field_by_name("double_value").unwrap().as_f64().unwrap())
                } else if c.has_field_by_name("bool_value") {
                    c.get_field_by_name("bool_value").unwrap().as_bool().unwrap().to_string()
                } else {
                    let v = c.get_field_by_name("int_value").and_then(|v| v.as_i64()).unwrap_or(0);
                    if ty == "f32" || ty == "f64" { format!("{v}.0") } else { v.to_string() }
                };
                let ty = if ty == "&'static str" && !c.has_field_by_name("string_value") { "i64" } else { ty };
                let _ = writeln!(code, "    pub const {name}: {ty} = {value};");
            }
            let _ = writeln!(code, "}}");
        }
    }

    for (name, path) in &services {
        let module = path.rsplit_once("::").map(|(m, t)| format!("{m}::{}", t.to_snake_case())).unwrap();
        let _ = writeln!(
            code,
            "impl crate::Service for crate::{path} {{\n    const TYPE_NAME: &'static str = {name:?};\n    type Request = crate::{module}::Request;\n    type Response = crate::{module}::Response;\n}}"
        );
    }
    for (name, path) in &actions {
        let module = path.rsplit_once("::").map(|(m, t)| format!("{m}::{}", t.to_snake_case())).unwrap();
        let _ = writeln!(
            code,
            "impl crate::Action for crate::{path} {{\n    const TYPE_NAME: &'static str = {name:?};\n    type Goal = crate::{module}::Goal;\n    type Result = crate::{module}::Result;\n    type Feedback = crate::{module}::Feedback;\n}}"
        );
    }
    fs::write(out_dir.join("_impls.rs"), code).unwrap();

    if env::var_os("CARGO_FEATURE_PYTHON").is_some() {
        fs::write(out_dir.join("_py.rs"), python::generate(&pool)).unwrap();
    }
}

/// Generation of the pyo3 bindings (see `src/py.rs` for the runtime part)
mod python {
    use std::fmt::Write as _;

    use heck::ToSnakeCase;
    use prost_reflect::{DescriptorPool, EnumDescriptor, FieldDescriptor, Kind, MessageDescriptor, Value};

    use super::{extension, rust_ident, rust_path};

    const PY_KEYWORDS: &[&str] = &[
        "False", "None", "True", "and", "as", "assert", "async", "await", "break", "class", "continue", "def", "del",
        "elif", "else", "except", "finally", "for", "from", "global", "if", "import", "in", "is", "lambda", "nonlocal",
        "not", "or", "pass", "raise", "return", "try", "while", "with", "yield",
    ];

    pub fn py_name(name: &str) -> String {
        if PY_KEYWORDS.contains(&name) { format!("{name}_") } else { name.to_string() }
    }

    pub fn class_ident(full_name: &str) -> String {
        format!("Py_{}", full_name.replace('.', "_"))
    }

    pub fn module_name(package: &str) -> String {
        package.replace('.', "_")
    }

    pub fn skip_message(msg: &MessageDescriptor) -> bool {
        let full = msg.full_name();
        if msg.is_map_entry() || msg.package_name() == "bitbots" {
            return true;
        }
        msg.package_name().starts_with("google.")
            && full != "google.protobuf.Timestamp"
            && full != "google.protobuf.Duration"
    }

    pub fn container_kind(msg: &MessageDescriptor) -> i32 {
        match extension(&msg.options(), "bitbots.kind").first() {
            Some(Value::EnumNumber(k)) => *k,
            _ => 0,
        }
    }

    fn is_proto3_optional(field: &FieldDescriptor) -> bool {
        field.field_descriptor_proto().proto3_optional()
    }

    /// Fields of real (non-synthetic) oneofs are generated by prost as enums and not supported here
    fn in_real_oneof(field: &FieldDescriptor) -> bool {
        field.containing_oneof().is_some() && !is_proto3_optional(field)
    }

    pub fn scalar_type(kind: &Kind) -> &'static str {
        match kind {
            Kind::Double => "f64",
            Kind::Float => "f32",
            Kind::Int32 | Kind::Sint32 | Kind::Sfixed32 | Kind::Enum(_) => "i32",
            Kind::Int64 | Kind::Sint64 | Kind::Sfixed64 => "i64",
            Kind::Uint32 | Kind::Fixed32 => "u32",
            Kind::Uint64 | Kind::Fixed64 => "u64",
            Kind::Bool => "bool",
            Kind::String => "String",
            Kind::Bytes => "::prost::bytes::Bytes",
            Kind::Message(_) => unreachable!(),
        }
    }

    fn gen_enum_attr(out: &mut String, e: &EnumDescriptor) {
        let values: Vec<String> = e.values().map(|v| format!("({:?}, {})", py_name(v.name()), v.number())).collect();
        let _ = writeln!(
            out,
            "    #[classattr]\n    fn {name}(py: Python<'_>) -> PyResult<Py<PyAny>> {{ make_int_enum(py, {name:?}, &[{values}]) }}",
            name = e.name(),
            values = values.join(", ")
        );
    }

    fn gen_container(out: &mut String, msg: &MessageDescriptor, kind: i32) {
        let ident = class_ident(msg.full_name());
        let _ = writeln!(
            out,
            "#[pyclass(name = {name:?}, module = \"bitbots_core.msgs.{module}\", frozen)]\npub struct {ident};\n#[pymethods]\nimpl {ident} {{",
            name = msg.name(),
            module = module_name(msg.package_name()),
        );
        let _ = writeln!(out, "    #[classattr]\n    const TYPE_NAME: &'static str = {:?};", msg.full_name());
        let kind_name = if kind == 1 { "service" } else { "action" };
        let _ = writeln!(out, "    #[classattr]\n    const KIND: &'static str = {kind_name:?};");
        for nested in msg.child_messages() {
            let _ = writeln!(
                out,
                "    #[classattr]\n    fn {name}(py: Python<'_>) -> Py<PyType> {{ py.get_type::<{nested_ident}>().unbind() }}",
                name = nested.name(),
                nested_ident = class_ident(nested.full_name())
            );
        }
        let _ = writeln!(out, "}}\n");
    }

    fn gen_message(out: &mut String, msg: &MessageDescriptor) {
        let ident = class_ident(msg.full_name());
        let rust = format!("crate::{}", rust_path(msg));
        let _ = writeln!(
            out,
            "#[pyclass(name = {name:?}, module = \"bitbots_core.msgs.{module}\", frozen)]\npub struct {ident}(pub MsgRef<{rust}>, pub ViewCache);\n",
            name = msg.name(),
            module = module_name(msg.package_name()),
        );

        let fields: Vec<FieldDescriptor> = msg.fields().filter(|f| !in_real_oneof(f) && !f.is_map()).collect();

        // PyMsg impl with repr
        let mut repr = String::new();
        for (i, f) in fields.iter().enumerate() {
            let r = rust_ident(f.name());
            let sep = if i == 0 { "" } else { ", " };
            let value = match (f.kind(), f.is_list()) {
                (Kind::Message(_), true) => format!("repr_list(&self.{r}, PyMsg::py_repr)"),
                (Kind::Message(m), false) if is_proto3_optional(f) => {
                    let _ = m;
                    format!("self.{r}.as_ref().map_or_else(|| \"None\".to_string(), PyMsg::py_repr)")
                }
                (Kind::Message(m), false) => format!(
                    "self.{r}.as_ref().map_or_else(|| PyMsg::py_repr(&<crate::{} as crate::Msg>::new()), PyMsg::py_repr)",
                    rust_path(&m)
                ),
                (_, true) => format!("repr_list(&self.{r}, PyScalar::repr)"),
                (_, false) => format!("PyScalar::repr(&self.{r})"),
            };
            let _ = writeln!(repr, "        s.push_str(\"{sep}{}=\"); s.push_str(&{value});", py_name(f.name()));
        }
        let _ = writeln!(
            out,
            "impl PyMsg for {rust} {{\n    type Class = {ident};\n    fn wrap(r: MsgRef<Self>) -> {ident} {{ {ident}(r, ViewCache::new({nfields})) }}\n    fn inner(c: &{ident}) -> &MsgRef<Self> {{ &c.0 }}\n    fn py_repr(&self) -> String {{\n        let mut s = String::from(\"{name}(\");\n{repr}        s.push(')');\n        s\n    }}\n}}\n",
            name = msg.name(),
            nfields = fields.len()
        );
        let _ = writeln!(
            out,
            "pub static CODEC_{ident}: Codec = Codec {{ type_name: {:?}, encode: encode_msg::<{rust}>, decode: decode_msg::<{rust}> }};\n",
            msg.full_name()
        );

        // Methods
        let _ = writeln!(out, "#[pymethods]\nimpl {ident} {{");
        let _ = writeln!(
            out,
            "    #[new]\n    #[pyo3(signature = (**kwargs))]\n    fn __new__(kwargs: Option<&Bound<'_, PyDict>>) -> PyResult<Self> {{\n        let s = Self::from_ref(MsgRef::owned(<{rust} as crate::Msg>::new()));\n        if let Some(kwargs) = kwargs {{ for (k, v) in kwargs.iter() {{ s.set_by_name(&k.extract::<String>()?, &v)?; }} }}\n        Ok(s)\n    }}"
        );
        let _ = writeln!(
            out,
            "    /// Returns a copy with the given fields replaced\n    #[pyo3(signature = (**kwargs))]\n    fn replace(&self, kwargs: Option<&Bound<'_, PyDict>>) -> PyResult<Self> {{\n        let s = Self::from_ref(MsgRef::owned(self.0.get()?));\n        if let Some(kwargs) = kwargs {{ for (k, v) in kwargs.iter() {{ s.set_by_name(&k.extract::<String>()?, &v)?; }} }}\n        Ok(s)\n    }}"
        );
        let _ = writeln!(
            out,
            "    /// Returns an independent deep copy\n    fn copy(&self) -> PyResult<Self> {{ Ok(Self::from_ref(MsgRef::owned(self.0.get()?))) }}\n    fn __copy__(&self) -> PyResult<Self> {{ self.copy() }}\n    fn __deepcopy__(&self, _memo: &Bound<'_, PyAny>) -> PyResult<Self> {{ self.copy() }}"
        );
        let _ = writeln!(
            out,
            "    /// Encodes the message (protobuf wire format)\n    fn serialize<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyBytes>> {{ let b = self.0.with(|m| ::prost::Message::encode_to_vec(m))?; Ok(PyBytes::new(py, &b)) }}"
        );
        let _ = writeln!(
            out,
            "    /// Decodes a message from the protobuf wire format\n    #[classmethod]\n    fn deserialize(_cls: &Bound<'_, PyType>, data: &Bound<'_, PyAny>) -> PyResult<Self> {{ Ok(Self::from_ref(MsgRef::owned(decode_bytes::<{rust}>(data)?))) }}"
        );
        let _ = writeln!(
            out,
            "    fn __eq__(&self, other: &Bound<'_, PyAny>) -> PyResult<bool> {{\n        match other.cast::<Self>() {{ Ok(o) => {{ let a = self.0.get()?; Ok(o.get().0.with(|b| *b == a)?) }} Err(_) => Ok(false) }}\n    }}"
        );
        let _ = writeln!(out, "    fn __repr__(&self) -> PyResult<String> {{ self.0.with(|m| PyMsg::py_repr(m)) }}");
        let _ = writeln!(
            out,
            "    fn __reduce__<'py>(&self, py: Python<'py>) -> PyResult<(Bound<'py, PyAny>, (&'static str, Bound<'py, PyBytes>))> {{ Ok((py.import(\"bitbots_core.msgs\")?.getattr(\"_load\")?, ({:?}, self.serialize(py)?))) }}",
            msg.full_name()
        );
        let _ = writeln!(
            out,
            "    /// Stamp of the header (or `timestamp`) in nanoseconds\n    fn _stamp_ns(&self) -> PyResult<Option<i64>> {{ self.0.with(|m| crate::Msg::stamp_ns(m)) }}"
        );
        let _ = writeln!(out, "    #[classattr]\n    const TYPE_NAME: &'static str = {:?};", msg.full_name());

        // Constants
        for c in extension(&msg.options(), "bitbots.constant") {
            let Value::Message(c) = c else { continue };
            let name = c.get_field_by_name("name").and_then(|v| v.as_str().map(str::to_string)).unwrap_or_default();
            let (ty, value) = if c.has_field_by_name("string_value") {
                ("&'static str", format!("{:?}", c.get_field_by_name("string_value").unwrap().as_str().unwrap()))
            } else if c.has_field_by_name("double_value") {
                ("f64", format!("{:?}", c.get_field_by_name("double_value").unwrap().as_f64().unwrap()))
            } else if c.has_field_by_name("bool_value") {
                ("bool", c.get_field_by_name("bool_value").unwrap().as_bool().unwrap().to_string())
            } else {
                ("i64", c.get_field_by_name("int_value").and_then(|v| v.as_i64()).unwrap_or(0).to_string())
            };
            let _ = writeln!(out, "    #[classattr]\n    const {name}: {ty} = {value};");
        }
        // Nested types
        for e in msg.child_enums() {
            gen_enum_attr(out, &e);
        }
        for nested in msg.child_messages() {
            if skip_message(&nested) {
                continue;
            }
            let _ = writeln!(
                out,
                "    #[classattr]\n    fn {name}(py: Python<'_>) -> Py<PyType> {{ py.get_type::<{nested_ident}>().unbind() }}",
                name = nested.name(),
                nested_ident = class_ident(nested.full_name())
            );
        }

        // Fields
        let mut setters = String::new();
        for (i, f) in fields.iter().enumerate() {
            let r = rust_ident(f.name());
            let pn = py_name(f.name());
            let optional = is_proto3_optional(f);
            let (get, set) = match (f.kind(), f.is_list()) {
                (Kind::Message(m), true) => {
                    let mr = format!("crate::{}", rust_path(&m));
                    (
                        format!(
                            "self.1.get(py, {i}, || Ok(Py::new(py, RepeatedField::messages(self.0.child(|m: &mut {rust}| Some(&mut m.{r}))))?.into_any()))"
                        ),
                        format!("let v = extract_all(v, extract_msg::<{mr}>)?; self.0.with(|m| m.{r} = v)"),
                    )
                }
                (Kind::Message(m), false) => {
                    let mr = format!("crate::{}", rust_path(&m));
                    if optional {
                        (
                            format!(
                                "if self.0.with(|m| m.{r}.is_none())? {{ return Ok(py.None()); }} wrap_msg(py, self.0.child(|m: &mut {rust}| m.{r}.as_mut()))"
                            ),
                            format!(
                                "let v = if v.is_none() {{ None }} else {{ Some(extract_msg::<{mr}>(v)?) }}; self.0.with(|m| m.{r} = v)"
                            ),
                        )
                    } else {
                        (
                            format!(
                                "self.1.get(py, {i}, || wrap_msg(py, self.0.child(|m: &mut {rust}| Some(m.{r}.get_or_insert_with(<{mr} as crate::Msg>::new)))))"
                            ),
                            format!("let v = extract_msg::<{mr}>(v)?; self.0.with(|m| m.{r} = Some(v))"),
                        )
                    }
                }
                (kind, true) => {
                    let t = scalar_type(&kind);
                    (
                        format!(
                            "self.1.get(py, {i}, || Ok(Py::new(py, RepeatedField::scalars(self.0.child(|m: &mut {rust}| Some(&mut m.{r}))))?.into_any()))"
                        ),
                        format!("let v = extract_all(v, <{t} as PyScalar>::from_py)?; self.0.with(|m| m.{r} = v)"),
                    )
                }
                (kind, false) => {
                    let t = scalar_type(&kind);
                    let t = if optional { format!("Option<{t}>") } else { t.to_string() };
                    (
                        format!("self.0.with(|m| m.{r}.clone())?.to_py(py)"),
                        format!("let v = <{t} as PyScalar>::from_py(v)?; self.0.with(|m| m.{r} = v)"),
                    )
                }
            };
            let _ = writeln!(
                out,
                "    #[getter]\n    #[pyo3(name = \"{pn}\")]\n    fn get_f{i}(&self, py: Python<'_>) -> PyResult<Py<PyAny>> {{ {get} }}\n    #[setter]\n    #[pyo3(name = \"{pn}\")]\n    fn set_f{i}(&self, v: &Bound<'_, PyAny>) -> PyResult<()> {{ {set} }}"
            );
            let _ = writeln!(setters, "            {pn:?} => self.set_f{i}(v),");
        }
        let _ = writeln!(out, "}}\n");
        let _ = writeln!(
            out,
            "impl {ident} {{\n    fn from_ref(r: MsgRef<{rust}>) -> Self {{ Self(r, ViewCache::new({})) }}\n}}",
            fields.len()
        );
        let _ = writeln!(
            out,
            "impl {ident} {{\n    fn set_by_name(&self, name: &str, v: &Bound<'_, PyAny>) -> PyResult<()> {{\n        match name {{\n{setters}            _ => Err(pyo3::exceptions::PyTypeError::new_err(format!(\"{} has no field '{{name}}'\"))),\n        }}\n    }}\n}}\n",
            msg.full_name()
        );
    }

    pub fn generate(pool: &DescriptorPool) -> String {
        let mut out = String::new();
        // package -> entries (python name if top level, class ident, codec)
        let mut modules: std::collections::BTreeMap<String, Vec<(Option<String>, String, bool)>> = Default::default();
        for msg in pool.all_messages() {
            if skip_message(&msg) {
                continue;
            }
            let kind = container_kind(&msg);
            if kind == 0 {
                gen_message(&mut out, &msg);
            } else {
                gen_container(&mut out, &msg, kind);
            }
            let top_level = msg.parent_message().is_none();
            modules.entry(module_name(msg.package_name())).or_default().push((
                top_level.then(|| msg.name().to_string()),
                class_ident(msg.full_name()),
                kind == 0,
            ));
        }
        for e in pool.all_enums() {
            assert!(
                e.parent_message().is_some()
                    || e.package_name() == "bitbots"
                    || e.package_name().starts_with("google."),
                "Top level enums are not supported by the Python bindings: {}",
                e.full_name()
            );
        }
        let _ = writeln!(
            out,
            "pub type ModuleEntry = (Option<&'static str>, Py<PyType>, Option<&'static Codec>);\npub fn modules(py: Python<'_>) -> PyResult<Vec<(&'static str, Vec<ModuleEntry>)>> {{\n    Ok(vec!["
        );
        for (module, entries) in &modules {
            let _ = writeln!(out, "        ({module:?}, vec![");
            for (name, ident, has_codec) in entries {
                let name = name.as_ref().map_or("None".to_string(), |n| format!("Some({n:?})"));
                let codec = if *has_codec { format!("Some(&CODEC_{ident})") } else { "None".into() };
                let _ = writeln!(out, "            ({name}, py.get_type::<{ident}>().unbind(), {codec}),");
            }
            let _ = writeln!(out, "        ]),");
        }
        let _ = writeln!(out, "    ])\n}}");
        let _ = ToSnakeCase::to_snake_case("");
        out
    }
}
