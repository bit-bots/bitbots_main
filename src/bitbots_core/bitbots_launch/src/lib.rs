//! Launch orchestration: a stripped down `ros2 launch` with YAML launch files.
//!
//! ```yaml
//! # bitbots_bringup/launch/highlevel.launch.yaml
//! args:
//!   sim: {default: "false", description: Run in simulation}
//!   localization: {default: "true"}
//! env:
//!   BB_USE_SIM_TIME: $(arg sim)          # simulation time for every node of this launch tree
//! actions:
//!   - include:
//!       file: $(find bitbots_bringup)/launch/motion.launch.yaml
//!       args: {sim: $(arg sim)}
//!   - group:
//!       if: $(arg localization)
//!       namespace: /                      # optional
//!       actions:
//!         - node:
//!             name: bitbots_localization
//!             exec: bitbots_localization  # cargo binary (target/{release,debug}) or executable on PATH
//!             params:
//!               - $(find bitbots_localization)/config/config.yaml
//!               - {particle_filter.particle_number: 500}
//!             remap: {line_mask_relative_pc: /line_mask_relative_pc}
//!             respawn: true
//!   - node: {name: behavior, python: bitbots_body_behavior.body_behavior, args: [--dsd, main.dsd]}
//! ```
//!
//! Substitutions: `$(arg name)`, `$(env NAME [default])`, `$(find package)`, `$(eq a b)`, `$(not x)`,
//! `$(and a b)`, `$(or a b)`, `$(if cond then else)`. Conditions (`if`/`unless`) accept `true/false/1/0`.
//! Node options: `name`, `exec` or `python`, `args`, `params`, `optional_params` (parameter files that are only
//! loaded if they exist, e.g. per robot overrides), `remap`, `namespace`, `env`, `respawn`, `respawn_delay`,
//! `required`, `rt_priority`, `cpus`, `log_level`, `if`, `unless`.

use std::{
    collections::{BTreeMap, HashMap},
    path::{Path, PathBuf},
    process::Stdio,
    sync::{Arc, OnceLock},
    time::Duration,
};

use anyhow::{Context as _, Result, anyhow, bail};
use serde::Deserialize;
use serde_yaml_ng::Value as Yaml;
use tokio::{
    io::{AsyncBufReadExt, BufReader},
    process::Command,
    sync::watch,
};

// ------------------------------------------------------------------------------------------ packages

/// Root of the workspace (env `BB_WORKSPACE`, else the closest parent containing `pixi.toml`)
pub fn workspace_root() -> PathBuf {
    if let Ok(ws) = std::env::var("BB_WORKSPACE") {
        return PathBuf::from(ws);
    }
    let mut dir = std::env::current_dir().unwrap_or_else(|_| PathBuf::from("."));
    loop {
        if dir.join("pixi.toml").exists() {
            return dir;
        }
        if !dir.pop() {
            return std::env::current_dir().unwrap_or_else(|_| PathBuf::from("."));
        }
    }
}

/// Files that mark a package directory: Rust crates, Python packages and packages without code (`package.toml`)
pub const PACKAGE_MARKERS: [&str; 3] = ["Cargo.toml", "pyproject.toml", "package.toml"];

/// All package directories below `src` (in a stable order)
fn package_dirs() -> &'static [PathBuf] {
    static DIRS: OnceLock<Vec<PathBuf>> = OnceLock::new();
    DIRS.get_or_init(|| {
        let mut dirs = Vec::new();
        let mut stack = vec![workspace_root().join("src")];
        while let Some(dir) = stack.pop() {
            let Ok(entries) = std::fs::read_dir(&dir) else { continue };
            if PACKAGE_MARKERS.iter().any(|f| dir.join(f).exists()) {
                dirs.push(dir.clone());
            }
            for entry in entries.flatten() {
                let path = entry.path();
                let name = entry.file_name();
                let name = name.to_string_lossy();
                if path.is_dir()
                    && !name.starts_with('.')
                    && !matches!(name.as_ref(), "target" | "build" | "install" | "log" | "node_modules" | "__pycache__")
                {
                    stack.push(path);
                }
            }
        }
        dirs.sort();
        dirs
    })
}

fn package_index() -> &'static HashMap<String, PathBuf> {
    static INDEX: OnceLock<HashMap<String, PathBuf>> = OnceLock::new();
    INDEX.get_or_init(|| {
        let mut index = HashMap::new();
        // Sorted, so the outermost directory of a name wins (e.g. a repository containing a package of its name)
        for dir in package_dirs() {
            if let Some(name) = dir.file_name().and_then(|n| n.to_str()) {
                index.entry(name.to_string()).or_insert_with(|| dir.clone());
            }
        }
        index
    })
}

/// Directory of a package of the workspace
pub fn find_package(name: &str) -> Result<PathBuf> {
    package_index()
        .get(name)
        .cloned()
        .ok_or_else(|| anyhow!("Package '{name}' not found in {}", workspace_root().join("src").display()))
}

/// Directories of all Python packages of the workspace: package directories containing `<name>/__init__.py`, and the
/// `python/` directories of packages with their Python sources there (maturin bindings like `bitbots_core`)
pub fn python_roots() -> Vec<String> {
    let mut roots = Vec::new();
    for dir in package_dirs() {
        if dir.file_name().is_some_and(|name| dir.join(name).join("__init__.py").exists()) {
            roots.push(dir.display().to_string());
        }
        let python = dir.join("python");
        let has_package = std::fs::read_dir(&python)
            .map(|entries| entries.flatten().any(|e| e.path().join("__init__.py").exists()))
            .unwrap_or(false);
        if has_package {
            roots.push(python.display().to_string());
        }
    }
    roots
}

/// Resolves an executable: cargo binaries of the workspace (newest of release/debug), then `PATH`
pub fn find_executable(name: &str) -> Result<PathBuf> {
    if name.contains('/') {
        return Ok(PathBuf::from(name));
    }
    let target =
        std::env::var("CARGO_TARGET_DIR").map(PathBuf::from).unwrap_or_else(|_| workspace_root().join("target"));
    let candidates: Vec<PathBuf> =
        ["release", "debug"].iter().map(|p| target.join(p).join(name)).filter(|p| p.is_file()).collect();
    if let Some(newest) = candidates.into_iter().max_by_key(|p| std::fs::metadata(p).and_then(|m| m.modified()).ok()) {
        return Ok(newest);
    }
    if let Some(paths) = std::env::var_os("PATH") {
        for dir in std::env::split_paths(&paths) {
            let p = dir.join(name);
            if p.is_file() {
                return Ok(p);
            }
        }
    }
    bail!("Executable '{name}' not found (build it with `pixi run build-core`)")
}

// ------------------------------------------------------------------------------------------ substitutions

/// Values of launch arguments and environment of a launch scope
#[derive(Debug, Clone, Default)]
pub struct Scope {
    pub args: BTreeMap<String, String>,
    pub env: BTreeMap<String, String>,
    pub namespace: String,
    pub file: PathBuf,
}

fn truthy(s: &str) -> Result<bool> {
    match s.trim().to_ascii_lowercase().as_str() {
        "true" | "1" | "yes" | "on" => Ok(true),
        "false" | "0" | "no" | "off" | "" => Ok(false),
        other => bail!("'{other}' is not a boolean"),
    }
}

/// Splits arguments of a substitution respecting quotes
fn split_args(s: &str) -> Vec<String> {
    let mut out = Vec::new();
    let mut cur = String::new();
    let mut quote = None;
    for c in s.chars() {
        match (quote, c) {
            (None, '"' | '\'') => quote = Some(c),
            (Some(q), c) if c == q => quote = None,
            (None, c) if c.is_whitespace() => {
                if !cur.is_empty() {
                    out.push(std::mem::take(&mut cur));
                }
            }
            _ => cur.push(c),
        }
    }
    if !cur.is_empty() || quote.is_some() {
        out.push(cur);
    }
    out
}

/// Expands all substitutions (innermost first)
pub fn substitute(text: &str, scope: &Scope) -> Result<String> {
    let mut s = text.to_string();
    for _ in 0..64 {
        // Find the innermost "$(" ... ")"
        let Some(start) = s.rfind("$(") else { return Ok(s) };
        let end =
            s[start..].find(')').map(|e| start + e).ok_or_else(|| anyhow!("Unclosed substitution in '{text}'"))?;
        let inner = &s[start + 2..end];
        let parts = split_args(inner);
        let (cmd, args) = parts.split_first().ok_or_else(|| anyhow!("Empty substitution in '{text}'"))?;
        let value = match (cmd.as_str(), args) {
            ("arg", [name]) => scope
                .args
                .get(name)
                .cloned()
                .ok_or_else(|| anyhow!("Launch argument '{name}' is not defined ({})", scope.file.display()))?,
            ("env", [name]) => scope
                .env
                .get(name)
                .cloned()
                .or_else(|| std::env::var(name).ok())
                .ok_or_else(|| anyhow!("Environment variable '{name}' is not set"))?,
            ("env", [name, default]) => {
                scope.env.get(name).cloned().or_else(|| std::env::var(name).ok()).unwrap_or_else(|| default.clone())
            }
            ("find", [pkg]) => find_package(pkg)?.display().to_string(),
            ("dirname", []) => scope.file.parent().map(|p| p.display().to_string()).unwrap_or_default(),
            ("eq", [a, b]) => (a == b).to_string(),
            ("not", [a]) => (!truthy(a)?).to_string(),
            ("and", items) => {
                items.iter().map(|i| truthy(i)).collect::<Result<Vec<_>>>()?.iter().all(|b| *b).to_string()
            }
            ("or", items) => {
                items.iter().map(|i| truthy(i)).collect::<Result<Vec<_>>>()?.iter().any(|b| *b).to_string()
            }
            ("if", [cond, a, b]) => {
                if truthy(cond)? {
                    a.clone()
                } else {
                    b.clone()
                }
            }
            _ => bail!("Unknown substitution '$({inner})' in {}", scope.file.display()),
        };
        s.replace_range(start..=end, &value);
    }
    bail!("Too many nested substitutions in '{text}'")
}

fn yaml_to_string(v: &Yaml) -> String {
    match v {
        Yaml::String(s) => s.clone(),
        Yaml::Bool(b) => b.to_string(),
        Yaml::Number(n) => n.to_string(),
        Yaml::Null => String::new(),
        other => serde_yaml_ng::to_string(other).unwrap_or_default().trim().to_string(),
    }
}

/// Substitutes all strings in a YAML value
fn substitute_yaml(v: &Yaml, scope: &Scope) -> Result<Yaml> {
    Ok(match v {
        Yaml::String(s) => {
            let out = substitute(s, scope)?;
            // Keep typed values for parameters (`$(arg rate)` -> number)
            if s.contains("$(") {
                serde_yaml_ng::from_str(&out).unwrap_or(Yaml::String(out))
            } else {
                Yaml::String(out)
            }
        }
        Yaml::Sequence(items) => {
            Yaml::Sequence(items.iter().map(|i| substitute_yaml(i, scope)).collect::<Result<_>>()?)
        }
        Yaml::Mapping(map) => {
            let mut out = serde_yaml_ng::Mapping::new();
            for (k, v) in map {
                out.insert(Yaml::String(substitute(&yaml_to_string(k), scope)?), substitute_yaml(v, scope)?);
            }
            Yaml::Mapping(out)
        }
        other => other.clone(),
    })
}

// ------------------------------------------------------------------------------------------ description

#[derive(Debug, Deserialize)]
struct ArgDecl {
    #[serde(default)]
    default: Option<Yaml>,
    #[serde(default)]
    #[allow(dead_code)]
    description: String,
}

#[derive(Debug, Deserialize, Default)]
struct LaunchFile {
    /// In declaration order, so defaults can refer to the arguments declared before them
    #[serde(default)]
    args: serde_yaml_ng::Mapping,
    #[serde(default)]
    env: BTreeMap<String, Yaml>,
    #[serde(default)]
    actions: Vec<Yaml>,
}

/// A process to start
#[derive(Debug, Clone)]
pub struct NodeSpec {
    pub name: String,
    pub program: PathBuf,
    pub args: Vec<String>,
    pub env: BTreeMap<String, String>,
    pub respawn: bool,
    pub respawn_delay: Duration,
    pub required: bool,
}

fn cond(map: &serde_yaml_ng::Mapping, scope: &Scope) -> Result<bool> {
    if let Some(v) = map.get("if")
        && !truthy(&substitute(&yaml_to_string(v), scope)?)?
    {
        return Ok(false);
    }
    if let Some(v) = map.get("unless")
        && truthy(&substitute(&yaml_to_string(v), scope)?)?
    {
        return Ok(false);
    }
    Ok(true)
}

fn get_str(map: &serde_yaml_ng::Mapping, key: &str, scope: &Scope) -> Result<Option<String>> {
    map.get(key).map(|v| substitute(&yaml_to_string(v), scope)).transpose()
}

/// Flattens an inline parameter mapping into `name:=value` overrides
fn flatten_params(prefix: &str, v: &Yaml, out: &mut Vec<String>) {
    match v {
        Yaml::Mapping(map) => {
            for (k, v) in map {
                let k = yaml_to_string(k);
                let p = if prefix.is_empty() { k } else { format!("{prefix}.{k}") };
                flatten_params(&p, v, out);
            }
        }
        other => {
            let value = match other {
                Yaml::String(s) => serde_json::to_string(s).unwrap_or_default(),
                _ => serde_json::to_string(other).unwrap_or_default(),
            };
            out.push(format!("{prefix}:={value}"));
        }
    }
}

fn node_spec(map: &serde_yaml_ng::Mapping, scope: &Scope) -> Result<NodeSpec> {
    let name = get_str(map, "name", scope)?.ok_or_else(|| anyhow!("Node without name in {}", scope.file.display()))?;
    let mut python_path = None;
    let (program, mut args) = if let Some(module) = get_str(map, "python", scope)? {
        // Make the Python packages of the workspace importable without installing them
        python_path = Some(python_roots().join(":"));
        (
            find_executable("python").or_else(|_| find_executable("python3"))?,
            vec!["-u".to_string(), "-m".to_string(), module],
        )
    } else {
        let exec = get_str(map, "exec", scope)?.unwrap_or_else(|| name.clone());
        (find_executable(&exec)?, Vec::new())
    };
    if let Some(Yaml::Sequence(extra)) = map.get("args") {
        for a in extra {
            args.push(substitute(&yaml_to_string(a), scope)?);
        }
    }
    args.extend(["--name".into(), name.clone()]);
    let ns = get_str(map, "namespace", scope)?.unwrap_or_else(|| scope.namespace.clone());
    if !ns.is_empty() && ns != "/" {
        args.extend(["--namespace".into(), ns]);
    }
    if let Some(Yaml::Sequence(params)) = map.get("params") {
        for p in params {
            match substitute_yaml(p, scope)? {
                Yaml::Mapping(m) => {
                    let mut overrides = Vec::new();
                    flatten_params("", &Yaml::Mapping(m), &mut overrides);
                    for o in overrides {
                        args.extend(["-p".into(), o]);
                    }
                }
                other => args.extend(["--params-file".into(), yaml_to_string(&other)]),
            }
        }
    }
    if let Some(Yaml::Sequence(files)) = map.get("optional_params") {
        for f in files {
            let file = substitute(&yaml_to_string(f), scope)?;
            if Path::new(&file).is_file() {
                args.extend(["--params-file".into(), file]);
            }
        }
    }
    if let Some(Yaml::Mapping(remaps)) = map.get("remap") {
        for (from, to) in remaps {
            args.extend([
                "--remap".into(),
                format!("{}:={}", substitute(&yaml_to_string(from), scope)?, substitute(&yaml_to_string(to), scope)?),
            ]);
        }
    }
    for (key, flag) in
        [("rt_priority", "--rt-priority"), ("log_level", "--log-level"), ("worker_threads", "--worker-threads")]
    {
        if let Some(v) = get_str(map, key, scope)? {
            args.extend([flag.into(), v]);
        }
    }
    if let Some(Yaml::Sequence(cpus)) = map.get("cpus") {
        let cpus: Vec<String> = cpus.iter().map(yaml_to_string).collect();
        args.extend(["--cpus".into(), cpus.join(",")]);
    }
    let mut env = scope.env.clone();
    if let Some(dir) = python_path {
        let existing = env.get("PYTHONPATH").cloned().or_else(|| std::env::var("PYTHONPATH").ok()).unwrap_or_default();
        env.insert("PYTHONPATH".into(), if existing.is_empty() { dir } else { format!("{dir}:{existing}") });
    }
    if let Some(Yaml::Mapping(e)) = map.get("env") {
        for (k, v) in e {
            env.insert(yaml_to_string(k), substitute(&yaml_to_string(v), scope)?);
        }
    }
    let flag = |key: &str| -> Result<bool> { get_str(map, key, scope)?.map_or(Ok(false), |v| truthy(&v)) };
    let respawn_delay = get_str(map, "respawn_delay", scope)?.and_then(|v| v.parse::<f64>().ok()).unwrap_or(1.0);
    Ok(NodeSpec {
        name,
        program,
        args,
        env,
        respawn: flag("respawn")?,
        respawn_delay: Duration::from_secs_f64(respawn_delay),
        required: flag("required")?,
    })
}

fn collect(actions: &[Yaml], scope: &Scope, out: &mut Vec<NodeSpec>) -> Result<()> {
    let mut scope = scope.clone();
    for action in actions {
        let Yaml::Mapping(map) = action else { bail!("Invalid action in {}: {action:?}", scope.file.display()) };
        let (kind, body) = map.iter().next().ok_or_else(|| anyhow!("Empty action in {}", scope.file.display()))?;
        let kind = yaml_to_string(kind);
        let body = match body {
            Yaml::Mapping(m) => m.clone(),
            _ => bail!("Action '{kind}' needs a mapping in {}", scope.file.display()),
        };
        if !cond(&body, &scope)? {
            continue;
        }
        match kind.as_str() {
            "node" => out.push(node_spec(&body, &scope)?),
            "include" => {
                let file = get_str(&body, "file", &scope)?.ok_or_else(|| anyhow!("include without file"))?;
                let mut args = BTreeMap::new();
                if let Some(Yaml::Mapping(a)) = body.get("args") {
                    for (k, v) in a {
                        args.insert(yaml_to_string(k), substitute(&yaml_to_string(v), &scope)?);
                    }
                }
                let mut inner = scope.clone();
                if let Some(ns) = get_str(&body, "namespace", &scope)? {
                    inner.namespace = ns;
                }
                load_into(Path::new(&file), &args, &inner, out)?;
            }
            "group" => {
                let mut inner = scope.clone();
                if let Some(ns) = get_str(&body, "namespace", &scope)? {
                    inner.namespace = ns;
                }
                if let Some(Yaml::Mapping(e)) = body.get("env") {
                    for (k, v) in e {
                        inner.env.insert(yaml_to_string(k), substitute(&yaml_to_string(v), &scope)?);
                    }
                }
                if let Some(Yaml::Sequence(a)) = body.get("actions") {
                    collect(a, &inner, out)?;
                }
            }
            "set_env" => {
                let name = get_str(&body, "name", &scope)?.ok_or_else(|| anyhow!("set_env without name"))?;
                let value = get_str(&body, "value", &scope)?.unwrap_or_default();
                scope.env.insert(name, value);
            }
            other => bail!("Unknown launch action '{other}' in {}", scope.file.display()),
        }
    }
    Ok(())
}

fn load_into(path: &Path, given: &BTreeMap<String, String>, parent: &Scope, out: &mut Vec<NodeSpec>) -> Result<()> {
    let text = std::fs::read_to_string(path).with_context(|| format!("Cannot read launch file {}", path.display()))?;
    let file: LaunchFile =
        serde_yaml_ng::from_str(&text).with_context(|| format!("Invalid launch file {}", path.display()))?;
    let mut scope = Scope {
        args: BTreeMap::new(),
        env: parent.env.clone(),
        namespace: parent.namespace.clone(),
        file: path.to_path_buf(),
    };
    let mut declared = Vec::new();
    for (name, decl) in &file.args {
        let name = yaml_to_string(name);
        let decl: ArgDecl = serde_yaml_ng::from_value(decl.clone())
            .with_context(|| format!("Invalid declaration of argument '{name}' in {}", path.display()))?;
        let value = match given.get(&name) {
            Some(v) => v.clone(),
            None => match &decl.default {
                Some(d) => substitute(&yaml_to_string(d), &scope)?,
                None => bail!("Launch argument '{name}' of {} is required", path.display()),
            },
        };
        scope.args.insert(name.clone(), value);
        declared.push(name);
    }
    for name in given.keys() {
        if !declared.contains(name) {
            eprintln!("Warning: argument '{name}' is not declared by {}", path.display());
        }
    }
    for (k, v) in &file.env {
        let v = substitute(&yaml_to_string(v), &scope)?;
        scope.env.insert(k.clone(), v);
    }
    collect(&file.actions, &scope, out)
}

/// Loads a launch file and returns the processes to start
pub fn load(path: &Path, args: &BTreeMap<String, String>) -> Result<Vec<NodeSpec>> {
    let mut out = Vec::new();
    load_into(path, args, &Scope { namespace: "/".into(), ..Default::default() }, &mut out)?;
    let mut names = std::collections::HashSet::new();
    for n in &out {
        if !names.insert(n.name.clone()) {
            bail!("Node name '{}' is used twice", n.name);
        }
    }
    Ok(out)
}

/// Resolves `pkg file` or a path to a launch file
pub fn resolve_launch_file(package_or_path: &str, file: Option<&str>) -> Result<PathBuf> {
    match file {
        Some(file) => {
            let pkg = find_package(package_or_path)?;
            let candidates = [pkg.join("launch").join(file), pkg.join(file)];
            candidates
                .into_iter()
                .find(|p| p.exists())
                .ok_or_else(|| anyhow!("Launch file {file} not found in {}", pkg.display()))
        }
        None => Ok(PathBuf::from(package_or_path)),
    }
}

// ------------------------------------------------------------------------------------------ execution

const COLORS: [&str; 6] = ["\x1b[36m", "\x1b[32m", "\x1b[35m", "\x1b[33m", "\x1b[34m", "\x1b[96m"];

async fn pipe_output(name: String, color: &'static str, reader: impl tokio::io::AsyncRead + Unpin, err: bool) {
    let mut lines = BufReader::new(reader).lines();
    while let Ok(Some(line)) = lines.next_line().await {
        if err {
            eprintln!("{color}[{name}]\x1b[0m {line}");
        } else {
            println!("{color}[{name}]\x1b[0m {line}");
        }
    }
}

fn signal_group(pid: u32, signal: i32) {
    unsafe {
        libc::kill(-(pid as i32), signal);
    }
}

async fn wait_stop(stop: &mut watch::Receiver<bool>) {
    let _ = stop.wait_for(|s| *s).await;
}

#[allow(clippy::disallowed_methods)] // Process supervision runs in wall time
async fn supervise(
    spec: NodeSpec,
    color: &'static str,
    mut stop: watch::Receiver<bool>,
    stop_all: Arc<watch::Sender<bool>>,
) {
    loop {
        let mut cmd = Command::new(&spec.program);
        cmd.args(&spec.args)
            .envs(&spec.env)
            .stdin(Stdio::null())
            .stdout(Stdio::piped())
            .stderr(Stdio::piped())
            .process_group(0);
        let launcher = std::process::id() as libc::pid_t;
        // SAFETY: only async signal safe calls between fork and exec
        unsafe {
            cmd.pre_exec(move || {
                // Nodes terminate with the launcher, even when it is killed without a chance to stop them
                if libc::prctl(libc::PR_SET_PDEATHSIG, libc::SIGTERM) != 0 || libc::getppid() != launcher {
                    libc::_exit(1);
                }
                Ok(())
            });
        }
        let mut child = match cmd.spawn() {
            Ok(c) => c,
            Err(e) => {
                eprintln!("{color}[{}]\x1b[0m failed to start {}: {e}", spec.name, spec.program.display());
                if spec.required {
                    stop_all.send_replace(true);
                }
                return;
            }
        };
        let pid = child.id().unwrap_or(0);
        eprintln!(
            "{color}[{}]\x1b[0m started (pid {pid}): {} {}",
            spec.name,
            spec.program.display(),
            spec.args.join(" ")
        );
        if let Some(out) = child.stdout.take() {
            tokio::spawn(pipe_output(spec.name.clone(), color, out, false));
        }
        if let Some(err) = child.stderr.take() {
            tokio::spawn(pipe_output(spec.name.clone(), color, err, true));
        }
        let status = tokio::select! {
            s = child.wait() => s.ok(),
            () = wait_stop(&mut stop) => {
                signal_group(pid, libc::SIGINT);
                match tokio::time::timeout(Duration::from_secs(5), child.wait()).await {
                    Ok(_) => {}
                    Err(_) => {
                        eprintln!("{color}[{}]\x1b[0m did not stop, terminating", spec.name);
                        signal_group(pid, libc::SIGTERM);
                        if tokio::time::timeout(Duration::from_secs(3), child.wait()).await.is_err() {
                            signal_group(pid, libc::SIGKILL);
                            let _ = child.wait().await;
                        }
                    }
                }
                return;
            }
        };
        eprintln!("{color}[{}]\x1b[0m exited ({})", spec.name, status.map_or("unknown".into(), |s| s.to_string()));
        if spec.required {
            eprintln!("{color}[{}]\x1b[0m is required, shutting down", spec.name);
            stop_all.send_replace(true);
            return;
        }
        if !spec.respawn || *stop.borrow() {
            return;
        }
        tokio::select! {
            () = tokio::time::sleep(spec.respawn_delay) => {}
            () = wait_stop(&mut stop) => return,
        }
    }
}

/// Starts all processes and supervises them until SIGINT/SIGTERM or a required node exits
pub async fn run(specs: Vec<NodeSpec>) -> Result<()> {
    let (tx, rx) = watch::channel(false);
    let tx = Arc::new(tx);
    let mut handles = Vec::new();
    for (i, spec) in specs.into_iter().enumerate() {
        handles.push(tokio::spawn(supervise(spec, COLORS[i % COLORS.len()], rx.clone(), tx.clone())));
    }
    let all_done = futures_join(handles);
    tokio::pin!(all_done);
    let mut rx2 = rx.clone();
    use tokio::signal::unix::{SignalKind, signal};
    let mut sigterm = signal(SignalKind::terminate())?;
    let mut sighup = signal(SignalKind::hangup())?;
    tokio::select! {
        () = &mut all_done => return Ok(()),
        _ = tokio::signal::ctrl_c() => {}
        _ = sigterm.recv() => {}
        _ = sighup.recv() => {}
        () = wait_stop(&mut rx2) => {}
    }
    eprintln!("Stopping all nodes...");
    tx.send_replace(true);
    all_done.await;
    Ok(())
}

async fn futures_join(handles: Vec<tokio::task::JoinHandle<()>>) {
    for h in handles {
        let _ = h.await;
    }
}

/// Prints the processes a launch file would start
pub fn print(specs: &[NodeSpec]) {
    for s in specs {
        let env: Vec<String> = s.env.iter().map(|(k, v)| format!("{k}={v}")).collect();
        println!("{}: {} {} {}", s.name, env.join(" "), s.program.display(), s.args.join(" "));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn substitutions() {
        let scope = Scope { args: BTreeMap::from([("sim".into(), "true".into())]), ..Default::default() };
        assert_eq!(substitute("$(if $(arg sim) hsl_kid labor)", &scope).unwrap(), "hsl_kid");
        assert_eq!(substitute("$(not $(arg sim))", &scope).unwrap(), "false");
        assert_eq!(substitute("x_$(eq $(arg sim) true)", &scope).unwrap(), "x_true");
        assert_eq!(substitute("$(env BB_SURELY_UNSET fallback)", &scope).unwrap(), "fallback");
        assert!(substitute("$(arg nope)", &scope).is_err());
    }

    #[test]
    fn launch_tree() {
        let dir = std::env::temp_dir().join(format!("bb_launch_{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let inner = dir.join("inner.launch.yaml");
        std::fs::write(&inner, "args:\n  rate: {default: '10'}\nactions:\n  - node: {name: b, exec: /bin/true, params: [{a: {b: $(arg rate)}}]}\n").unwrap();
        let outer = dir.join("outer.launch.yaml");
        std::fs::write(
            &outer,
            format!(
                "args:\n  sim: {{default: 'false'}}\nenv:\n  BB_USE_SIM_TIME: $(arg sim)\nactions:\n  - node: {{name: a, exec: /bin/true, remap: {{x: y}}, if: $(not $(arg sim))}}\n  - group:\n      namespace: /robot\n      actions:\n        - include: {{file: {}, args: {{rate: '20'}}}}\n",
                inner.display()
            ),
        )
        .unwrap();
        let specs = load(&outer, &BTreeMap::new()).unwrap();
        assert_eq!(specs.len(), 2);
        assert!(specs[0].args.contains(&"x:=y".to_string()));
        assert_eq!(specs[0].env.get("BB_USE_SIM_TIME").map(String::as_str), Some("false"));
        assert!(specs[1].args.contains(&"a.b:=20".to_string()), "{:?}", specs[1].args);
        assert!(specs[1].args.contains(&"/robot".to_string()));
        let sim = load(&outer, &BTreeMap::from([("sim".to_string(), "true".to_string())])).unwrap();
        assert_eq!(sim.len(), 1);
    }

    #[test]
    fn defaults_can_use_earlier_arguments() {
        let dir = std::env::temp_dir().join(format!("bb_launch_defaults_{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let file = dir.join("defaults.launch.yaml");
        // `sim` sorts after `field`, the declaration order decides
        std::fs::write(
            &file,
            "args:\n  sim: {default: 'false'}\n  field: {default: $(if $(arg sim) hsl_kid labor)}\nactions:\n  - node: {name: a, exec: /bin/true, params: [{field: $(arg field)}]}\n",
        )
        .unwrap();
        let field = |args: &[(&str, &str)]| {
            let given = args.iter().map(|(k, v)| (k.to_string(), v.to_string())).collect();
            load(&file, &given).unwrap()[0].args.clone()
        };
        assert!(field(&[]).contains(&"field:=\"labor\"".to_string()));
        assert!(field(&[("sim", "true")]).contains(&"field:=\"hsl_kid\"".to_string()));
        assert!(field(&[("sim", "true"), ("field", "x")]).contains(&"field:=\"x\"".to_string()));
    }

    #[test]
    fn optional_params_are_loaded_only_if_they_exist() {
        let dir = std::env::temp_dir().join(format!("bb_launch_optional_{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let existing = dir.join("existing.yaml");
        std::fs::write(&existing, "a: 1\n").unwrap();
        let file = dir.join("optional.launch.yaml");
        std::fs::write(
            &file,
            format!(
                "actions:\n  - node: {{name: a, exec: /bin/true, optional_params: [{}, {}]}}\n",
                existing.display(),
                dir.join("missing.yaml").display()
            ),
        )
        .unwrap();
        let specs = load(&file, &BTreeMap::new()).unwrap();
        let files: Vec<&String> = specs[0].args.windows(2).filter(|w| w[0] == "--params-file").map(|w| &w[1]).collect();
        assert_eq!(files, vec![&existing.display().to_string()]);
    }
}
