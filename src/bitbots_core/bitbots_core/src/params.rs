//! Parameters: statically declared structs, validation, loading from files and runtime reconfiguration.
//!
//! Parameters of a node are declared as a struct deriving [`Params`](derive@crate::Params):
//!
//! ```ignore
//! #[derive(bitbots_core::Params, Clone, Debug)]
//! pub struct Config {
//!     /// Rate of the filter in Hz
//!     #[param(default = 25.0, min = 1.0, max = 200.0, read_only)]
//!     pub rate: f64,
//!     /// Nested structs become dotted parameter names (`scoring.lines`)
//!     pub scoring: ScoringConfig,
//! }
//! let params = node.params::<Config>()?;   // ParamHandle<Config>
//! let rate = params.get().rate;            // Arc<Config>, cheap
//! params.changed().await;                  // react to reconfiguration
//! ```
//!
//! Values are resolved in this order (later wins): struct defaults, parameter files (`--params-file`),
//! overrides (`-p name:=value`), runtime updates (CLI/web UI/other nodes via the parameter protocol).
//!
//! The parameter protocol is implemented on top of zenoh queryables with JSON payloads
//! (see [`crate::names::Keys::params`]), so it is usable from every language and tool.
//! The global blackboard ([`crate::blackboard`]) is a node using the same protocol without declarations.

use std::{
    collections::BTreeMap,
    path::Path,
    sync::{Arc, Weak},
};

use anyhow::{Context as _, Result, bail};
use parking_lot::Mutex;
use serde::{Deserialize, Serialize};
#[doc(hidden)]
pub use serde_json as __serde_json;
pub use serde_json::Value;
use tokio::sync::watch;

#[derive(Clone, Copy, Debug, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum ParamKind {
    Bool,
    Int,
    Double,
    String,
    BoolArray,
    IntArray,
    DoubleArray,
    StringArray,
    /// Undeclared or structured value (blackboard)
    Any,
}

/// Description of one parameter
#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub struct ParamDescriptor {
    /// Dotted path, e.g. `particle_filter.rate`
    pub path: String,
    pub kind: ParamKind,
    #[serde(default)]
    pub description: String,
    pub default: Value,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub min: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max: Option<f64>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub choices: Vec<Value>,
    /// Read only parameters can only be set at startup (files/overrides)
    #[serde(default)]
    pub read_only: bool,
}

impl ParamDescriptor {
    /// Checks the type and constraints of a value
    pub fn validate(&self, value: &Value) -> std::result::Result<(), String> {
        let type_ok = match self.kind {
            ParamKind::Bool => value.is_boolean(),
            ParamKind::Int => value.is_i64() || value.is_u64(),
            ParamKind::Double => value.is_number(),
            ParamKind::String => value.is_string(),
            ParamKind::BoolArray => value.as_array().is_some_and(|a| a.iter().all(Value::is_boolean)),
            ParamKind::IntArray => value.as_array().is_some_and(|a| a.iter().all(|v| v.is_i64() || v.is_u64())),
            ParamKind::DoubleArray => value.as_array().is_some_and(|a| a.iter().all(Value::is_number)),
            ParamKind::StringArray => value.as_array().is_some_and(|a| a.iter().all(Value::is_string)),
            ParamKind::Any => true,
        };
        if !type_ok {
            return Err(format!("expected {:?}, got {value}", self.kind));
        }
        let check_range = |x: f64| -> std::result::Result<(), String> {
            if let Some(min) = self.min
                && x < min
            {
                return Err(format!("{x} is below the minimum {min}"));
            }
            if let Some(max) = self.max
                && x > max
            {
                return Err(format!("{x} is above the maximum {max}"));
            }
            Ok(())
        };
        if let Some(x) = value.as_f64() {
            check_range(x)?;
        } else if let Some(items) = value.as_array() {
            for x in items.iter().filter_map(Value::as_f64) {
                check_range(x)?;
            }
        }
        if !self.choices.is_empty() && !self.choices.contains(value) {
            return Err(format!("{value} is not one of {:?}", self.choices));
        }
        Ok(())
    }
}

/// Metadata of a field given via `#[param(...)]` attributes
#[derive(Clone, Copy, Debug, Default)]
pub struct FieldMeta {
    pub description: &'static str,
    pub min: Option<f64>,
    pub max: Option<f64>,
    pub choices: &'static [&'static str],
    pub read_only: bool,
}

/// A type that can be a parameter (scalars, strings, vectors, options and nested [`Params`] structs)
pub trait ParamField: Clone + Send + Sync + 'static {
    const KIND: ParamKind;
    fn to_value(&self) -> Value;
    fn from_value(v: &Value) -> std::result::Result<Self, String>;
    fn default_value() -> Self;

    fn describe(path: &str, meta: FieldMeta, default: &Self, out: &mut Vec<ParamDescriptor>) {
        out.push(ParamDescriptor {
            path: path.to_string(),
            kind: Self::KIND,
            description: meta.description.to_string(),
            default: default.to_value(),
            min: meta.min,
            max: meta.max,
            choices: meta.choices.iter().map(|c| Value::String((*c).to_string())).collect(),
            read_only: meta.read_only,
        });
    }
}

/// A struct of parameters. Derive it with `#[derive(bitbots_core::Params)]`.
pub trait Params: Clone + Send + Sync + 'static {
    /// Values of the `#[param(default = ...)]` attributes
    fn defaults() -> Self;
    /// Descriptors of all (nested) fields
    fn describe(prefix: &str, out: &mut Vec<ParamDescriptor>);
    /// Value tree (JSON object)
    fn to_value(&self) -> Value;
    /// Builds the struct from a value tree. Missing fields keep their defaults.
    fn from_value(v: &Value) -> std::result::Result<Self, String>;

    /// All descriptors
    fn descriptors() -> Vec<ParamDescriptor> {
        let mut out = Vec::new();
        Self::describe("", &mut out);
        out
    }
}

impl<T: Params> ParamField for T {
    const KIND: ParamKind = ParamKind::Any;
    fn to_value(&self) -> Value {
        Params::to_value(self)
    }
    fn from_value(v: &Value) -> std::result::Result<Self, String> {
        <T as Params>::from_value(v)
    }
    fn default_value() -> Self {
        T::defaults()
    }
    fn describe(path: &str, _meta: FieldMeta, _default: &Self, out: &mut Vec<ParamDescriptor>) {
        T::describe(path, out);
    }
}

macro_rules! int_field {
    ($($t:ty),*) => {$(
        impl ParamField for $t {
            const KIND: ParamKind = ParamKind::Int;
            fn to_value(&self) -> Value { Value::from(*self) }
            fn from_value(v: &Value) -> std::result::Result<Self, String> {
                if let Some(i) = v.as_i64() {
                    <$t>::try_from(i).map_err(|_| format!("{i} out of range for {}", stringify!($t)))
                } else if let Some(u) = v.as_u64() {
                    <$t>::try_from(u).map_err(|_| format!("{u} out of range for {}", stringify!($t)))
                } else if let Some(f) = v.as_f64().filter(|f| f.fract() == 0.0) {
                    Ok(f as $t)
                } else {
                    Err(format!("expected an integer, got {v}"))
                }
            }
            fn default_value() -> Self { 0 }
        }
    )*};
}
int_field!(i32, i64, u8, u16, u32, u64, usize);

macro_rules! float_field {
    ($($t:ty),*) => {$(
        impl ParamField for $t {
            const KIND: ParamKind = ParamKind::Double;
            fn to_value(&self) -> Value { serde_json::Number::from_f64(f64::from(*self)).map_or(Value::Null, Value::Number) }
            fn from_value(v: &Value) -> std::result::Result<Self, String> {
                v.as_f64().map(|f| f as $t).ok_or_else(|| format!("expected a number, got {v}"))
            }
            fn default_value() -> Self { 0.0 }
        }
    )*};
}
float_field!(f32, f64);

impl ParamField for bool {
    const KIND: ParamKind = ParamKind::Bool;
    fn to_value(&self) -> Value {
        Value::Bool(*self)
    }
    fn from_value(v: &Value) -> std::result::Result<Self, String> {
        v.as_bool().ok_or_else(|| format!("expected a bool, got {v}"))
    }
    fn default_value() -> Self {
        false
    }
}

impl ParamField for String {
    const KIND: ParamKind = ParamKind::String;
    fn to_value(&self) -> Value {
        Value::String(self.clone())
    }
    fn from_value(v: &Value) -> std::result::Result<Self, String> {
        v.as_str().map(str::to_string).ok_or_else(|| format!("expected a string, got {v}"))
    }
    fn default_value() -> Self {
        String::new()
    }
}

impl<T: ParamField> ParamField for Vec<T> {
    const KIND: ParamKind = match T::KIND {
        ParamKind::Bool => ParamKind::BoolArray,
        ParamKind::Int => ParamKind::IntArray,
        ParamKind::Double => ParamKind::DoubleArray,
        ParamKind::String => ParamKind::StringArray,
        _ => ParamKind::Any,
    };
    fn to_value(&self) -> Value {
        Value::Array(self.iter().map(T::to_value).collect())
    }
    fn from_value(v: &Value) -> std::result::Result<Self, String> {
        v.as_array().ok_or_else(|| format!("expected a list, got {v}"))?.iter().map(T::from_value).collect()
    }
    fn default_value() -> Self {
        Vec::new()
    }
    fn describe(path: &str, meta: FieldMeta, default: &Self, out: &mut Vec<ParamDescriptor>) {
        out.push(ParamDescriptor {
            path: path.to_string(),
            kind: Self::KIND,
            description: meta.description.to_string(),
            default: default.to_value(),
            min: meta.min,
            max: meta.max,
            choices: Vec::new(),
            read_only: meta.read_only,
        });
    }
}

/// Joins a prefix and a field name to a dotted path
pub fn join_path(prefix: &str, name: &str) -> String {
    if prefix.is_empty() { name.to_string() } else { format!("{prefix}.{name}") }
}

// ------------------------------------------------------------------------------------------ value trees

/// Reads a dotted path from a value tree
pub fn tree_get<'a>(tree: &'a Value, path: &str) -> Option<&'a Value> {
    if path.is_empty() {
        return Some(tree);
    }
    path.split('.').try_fold(tree, |v, key| v.get(key))
}

/// Writes a dotted path into a value tree, creating intermediate objects
pub fn tree_set(tree: &mut Value, path: &str, value: Value) {
    let mut cur = tree;
    let parts: Vec<&str> = path.split('.').collect();
    for (i, key) in parts.iter().enumerate() {
        if !cur.is_object() {
            *cur = Value::Object(Default::default());
        }
        let obj = cur.as_object_mut().unwrap();
        if i == parts.len() - 1 {
            obj.insert((*key).to_string(), value);
            return;
        }
        cur = obj.entry((*key).to_string()).or_insert_with(|| Value::Object(Default::default()));
    }
}

/// Flattens a value tree into dotted paths (leaves are non-object values)
pub fn flatten(tree: &Value, prefix: &str, out: &mut BTreeMap<String, Value>) {
    match tree {
        Value::Object(map) if !map.is_empty() => {
            for (k, v) in map {
                flatten(v, &join_path(prefix, k), out);
            }
        }
        other => {
            out.insert(prefix.to_string(), other.clone());
        }
    }
}

/// Converts YAML to JSON values (YAML integers stay integers)
pub fn yaml_to_json(v: serde_yaml_ng::Value) -> Value {
    serde_json::to_value(v).unwrap_or(Value::Null)
}

/// Parses an override value (`-p name:=value`) as YAML scalar or list
pub fn parse_override_value(text: &str) -> Value {
    serde_yaml_ng::from_str::<serde_yaml_ng::Value>(text)
        .map(yaml_to_json)
        .unwrap_or_else(|_| Value::String(text.into()))
}

/// Loads a parameter file for a node.
///
/// Supported formats:
/// - ROS 2 style: `{<node name>|<node fqn>|/**: {ros__parameters: {...}}}` (only matching sections are used)
/// - plain nested mapping of parameter values
pub fn load_param_file(path: &Path, node_name: &str, node_fqn: &str) -> Result<BTreeMap<String, Value>> {
    let text =
        std::fs::read_to_string(path).with_context(|| format!("Cannot read parameter file {}", path.display()))?;
    let yaml: serde_yaml_ng::Value =
        serde_yaml_ng::from_str(&text).with_context(|| format!("Invalid YAML in {}", path.display()))?;
    let tree = yaml_to_json(yaml);
    let mut out = BTreeMap::new();
    let Some(map) = tree.as_object() else {
        if tree.is_null() {
            return Ok(out);
        }
        bail!("Parameter file {} must contain a mapping", path.display());
    };
    let ros_style = map.values().any(|v| v.get("ros__parameters").is_some());
    if ros_style {
        let fqn_no_slash = node_fqn.trim_start_matches('/');
        for key in ["/**", node_name, node_fqn, fqn_no_slash] {
            if let Some(params) = map.get(key).and_then(|v| v.get("ros__parameters")) {
                flatten(params, "", &mut out);
            }
        }
    } else {
        flatten(&tree, "", &mut out);
    }
    Ok(out)
}

// ------------------------------------------------------------------------------------------ store

type Listener = Box<dyn Fn(&Value) -> std::result::Result<(), String> + Send + Sync>;

struct Declaration {
    prefix: String,
    apply: Listener,
}

struct StoreInner {
    descriptors: BTreeMap<String, ParamDescriptor>,
    values: Value,
    declarations: Vec<Declaration>,
    initialized: bool,
}

/// Untyped parameter storage of a node (shared by the typed handles and the parameter protocol)
pub struct ParamStore {
    inner: Mutex<StoreInner>,
    /// Startup values from files and overrides, flattened
    startup: BTreeMap<String, Value>,
    /// Accept parameters without declaration (blackboard)
    allow_undeclared: bool,
    events: watch::Sender<BTreeMap<String, Value>>,
}

/// Result of setting parameters: per path `None` on success or the error message
pub type SetResults = BTreeMap<String, Option<String>>;

impl ParamStore {
    pub fn new(startup: BTreeMap<String, Value>, allow_undeclared: bool) -> Arc<Self> {
        let mut values = Value::Object(Default::default());
        if allow_undeclared {
            for (path, v) in &startup {
                tree_set(&mut values, path, v.clone());
            }
        }
        Arc::new(Self {
            inner: Mutex::new(StoreInner {
                descriptors: BTreeMap::new(),
                values,
                declarations: Vec::new(),
                initialized: false,
            }),
            startup,
            allow_undeclared,
            events: watch::Sender::new(BTreeMap::new()),
        })
    }

    /// Declares parameters with their descriptors and default tree below `prefix`.
    /// Applies startup values and returns the resulting tree of this declaration.
    /// `apply` is called with the new tree of the declaration on every change.
    pub fn declare(
        &self,
        prefix: &str,
        descriptors: Vec<ParamDescriptor>,
        defaults: Value,
        apply: Listener,
    ) -> Result<Value> {
        let mut inner = self.inner.lock();
        let mut tree = defaults;
        let mut errors = Vec::new();
        for d in &descriptors {
            let full = join_path(prefix, &d.path);
            if inner.descriptors.contains_key(&full) {
                bail!("Parameter '{full}' is declared twice");
            }
            if let Some(v) = self.startup.get(&full) {
                match d.validate(v) {
                    Ok(()) => tree_set(&mut tree, &d.path, v.clone()),
                    Err(e) => errors.push(format!("{full}: {e}")),
                }
            }
        }
        if !errors.is_empty() {
            bail!("Invalid parameter values:\n  {}", errors.join("\n  "));
        }
        apply(&tree).map_err(|e| anyhow::anyhow!("Invalid parameters: {e}"))?;
        for d in descriptors {
            let full = join_path(prefix, &d.path);
            inner.descriptors.insert(full.clone(), ParamDescriptor { path: full, ..d });
        }
        if prefix.is_empty() {
            if let (Some(dst), Some(src)) = (inner.values.as_object_mut(), tree.as_object()) {
                for (k, v) in src {
                    dst.insert(k.clone(), v.clone());
                }
            }
        } else {
            tree_set(&mut inner.values, prefix, tree.clone());
        }
        inner.declarations.push(Declaration { prefix: prefix.to_string(), apply });
        Ok(tree)
    }

    /// Paths of startup values that do not belong to any declaration (likely typos)
    pub fn unknown_startup_values(&self) -> Vec<String> {
        let inner = self.inner.lock();
        self.startup.keys().filter(|k| !inner.descriptors.contains_key(*k)).cloned().collect()
    }

    pub fn mark_initialized(&self) {
        self.inner.lock().initialized = true;
    }

    pub fn descriptors(&self) -> Vec<ParamDescriptor> {
        let inner = self.inner.lock();
        if self.allow_undeclared {
            let mut flat = BTreeMap::new();
            flatten(&inner.values, "", &mut flat);
            return flat
                .into_iter()
                .filter(|(k, _)| !k.is_empty())
                .map(|(path, v)| ParamDescriptor {
                    path,
                    kind: ParamKind::Any,
                    description: String::new(),
                    default: v,
                    min: None,
                    max: None,
                    choices: Vec::new(),
                    read_only: false,
                })
                .collect();
        }
        inner.descriptors.values().cloned().collect()
    }

    pub fn values(&self) -> Value {
        self.inner.lock().values.clone()
    }

    pub fn get(&self, path: &str) -> Option<Value> {
        tree_get(&self.inner.lock().values, path).cloned()
    }

    /// Sets parameters atomically per declaration. Values are validated against the descriptors.
    pub fn set(&self, updates: BTreeMap<String, Value>) -> SetResults {
        let mut results = SetResults::new();
        let mut inner = self.inner.lock();
        let mut accepted = BTreeMap::new();
        for (path, value) in updates {
            let check = match inner.descriptors.get(&path) {
                Some(d) if d.read_only && inner.initialized => Err("parameter is read only".to_string()),
                Some(d) => d.validate(&value),
                None if self.allow_undeclared => Ok(()),
                None => Err("parameter is not declared".to_string()),
            };
            match check {
                Ok(()) => {
                    accepted.insert(path.clone(), value);
                    results.insert(path, None);
                }
                Err(e) => {
                    results.insert(path, Some(e));
                }
            }
        }
        if accepted.is_empty() {
            return results;
        }
        let mut new_values = inner.values.clone();
        for (path, value) in &accepted {
            tree_set(&mut new_values, path, value.clone());
        }
        // Let the typed declarations validate and apply the new values
        for decl in &inner.declarations {
            let affected =
                accepted.keys().any(|p| decl.prefix.is_empty() || p.starts_with(&format!("{}.", decl.prefix)));
            if !affected {
                continue;
            }
            let sub = tree_get(&new_values, &decl.prefix).cloned().unwrap_or(Value::Null);
            if let Err(e) = (decl.apply)(&sub) {
                for path in accepted.keys() {
                    results.insert(path.clone(), Some(e.clone()));
                }
                return results;
            }
        }
        inner.values = new_values;
        drop(inner);
        self.events.send_replace(accepted);
        results
    }

    /// Receives the changed values of every successful update
    pub fn subscribe_events(&self) -> watch::Receiver<BTreeMap<String, Value>> {
        self.events.subscribe()
    }
}

/// Typed access to the parameters of a node. Cheap to clone.
#[derive(Clone)]
pub struct ParamHandle<P> {
    rx: watch::Receiver<Arc<P>>,
    store: Weak<ParamStore>,
    prefix: String,
}

impl<P: Params> ParamHandle<P> {
    /// Declares `P` below `prefix` in the store
    pub fn declare(store: &Arc<ParamStore>, prefix: &str) -> Result<Self> {
        let (tx, rx) = watch::channel(Arc::new(P::defaults()));
        let tree = store.declare(
            prefix,
            P::descriptors(),
            Params::to_value(&P::defaults()),
            Box::new(move |v| {
                let p = P::from_value(v)?;
                tx.send_replace(Arc::new(p));
                Ok(())
            }),
        )?;
        let _ = tree;
        let mut rx = rx;
        // The startup values are the initial state, not a change
        rx.borrow_and_update();
        Ok(Self { rx, store: Arc::downgrade(store), prefix: prefix.to_string() })
    }

    /// Current parameters
    #[inline]
    pub fn get(&self) -> Arc<P> {
        self.rx.borrow().clone()
    }

    /// Waits until the parameters changed and returns the new values
    pub async fn changed(&mut self) -> Arc<P> {
        let _ = self.rx.changed().await;
        self.rx.borrow_and_update().clone()
    }

    /// Whether the parameters changed since the last [`ParamHandle::get_if_changed`]/[`ParamHandle::changed`]
    pub fn get_if_changed(&mut self) -> Option<Arc<P>> {
        if self.rx.has_changed().unwrap_or(false) { Some(self.rx.borrow_and_update().clone()) } else { None }
    }

    /// Sets a parameter of this struct from code (validated like external updates)
    pub fn set(&self, path: &str, value: Value) -> std::result::Result<(), String> {
        let store = self.store.upgrade().ok_or("Node is shut down")?;
        let full = join_path(&self.prefix, path);
        let results = store.set(BTreeMap::from([(full.clone(), value)]));
        match results.get(&full) {
            Some(None) => Ok(()),
            Some(Some(e)) => Err(e.clone()),
            None => Err("unknown parameter".into()),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[derive(Clone, Debug, PartialEq)]
    struct Inner {
        factor: f64,
    }
    impl Params for Inner {
        fn defaults() -> Self {
            Self { factor: 0.5 }
        }
        fn describe(prefix: &str, out: &mut Vec<ParamDescriptor>) {
            f64::describe(
                &join_path(prefix, "factor"),
                FieldMeta { min: Some(0.0), max: Some(1.0), ..Default::default() },
                &0.5,
                out,
            );
        }
        fn to_value(&self) -> Value {
            serde_json::json!({"factor": self.factor})
        }
        fn from_value(v: &Value) -> std::result::Result<Self, String> {
            Ok(Self { factor: v.get("factor").map(f64::from_value).transpose()?.unwrap_or(0.5) })
        }
    }

    #[test]
    fn store_validation_and_updates() {
        let startup = BTreeMap::from([("lines.factor".to_string(), Value::from(0.25))]);
        let store = ParamStore::new(startup, false);
        let handle = ParamHandle::<Inner>::declare(&store, "lines").unwrap();
        assert_eq!(handle.get().factor, 0.25);
        let r = store.set(BTreeMap::from([("lines.factor".to_string(), Value::from(2.0))]));
        assert!(r["lines.factor"].is_some(), "out of range must be rejected");
        assert!(handle.set("factor", Value::from(0.75)).is_ok());
        assert_eq!(handle.get().factor, 0.75);
        assert_eq!(store.get("lines.factor"), Some(Value::from(0.75)));
        assert!(store.set(BTreeMap::from([("nope".to_string(), Value::from(1))]))["nope"].is_some());
    }

    #[test]
    fn ros_style_files() {
        let dir = std::env::temp_dir().join(format!("bb_params_{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let file = dir.join("p.yaml");
        std::fs::write(&file, "/**:\n  ros__parameters:\n    a: 1\nloc:\n  ros__parameters:\n    b:\n      c: [1.0, 2.0]\nother:\n  ros__parameters:\n    d: 3\n").unwrap();
        let values = load_param_file(&file, "loc", "/loc").unwrap();
        assert_eq!(values.get("a"), Some(&Value::from(1)));
        assert_eq!(values.get("b.c"), Some(&serde_json::json!([1.0, 2.0])));
        assert!(!values.contains_key("d"));
    }
}
