//! RF-DETR model: model directory, class names and the ONNX Runtime session (port of `model_config.cpp` and
//! `rfdetr_handler.cpp`).

use std::{
    collections::HashMap,
    path::{Path, PathBuf},
    sync::Once,
};

use anyhow::{Context as _, Result, anyhow, bail};
use ort::{
    execution_providers::{
        CUDAExecutionProvider, ExecutionProvider, ExecutionProviderDispatch, TensorRTExecutionProvider,
        WebGPUExecutionProvider,
    },
    session::{Session, builder::GraphOptimizationLevel},
    value::Tensor,
};

use crate::{
    image::{BgrImage, MonoImage},
    processing::{self, Candidate},
};

/// Class names of the detection head (`model_config.yaml` of the model directory)
pub fn load_class_names(model_dir: &Path) -> Result<Vec<String>> {
    let path = model_dir.join("model_config.yaml");
    let text = std::fs::read_to_string(&path)
        .with_context(|| format!("model_config.yaml not found at: {}", path.display()))?;
    let root: serde_yaml_ng::Value = serde_yaml_ng::from_str(&text)?;
    let classes: Vec<String> = root
        .get("detection")
        .and_then(|d| d.get("classes"))
        .and_then(|c| c.as_sequence())
        .map(|s| s.iter().filter_map(|v| v.as_str().map(str::to_string)).collect())
        .unwrap_or_default();
    if classes.is_empty() {
        bail!("model_config.yaml at '{}' has no (or empty) detection.classes", path.display());
    }
    Ok(classes)
}

/// The model directory: the path itself, or the model package of the environment
/// (`$CONDA_PREFIX/share/bitbots_model_<path>`)
pub fn resolve_model_path(path: &str) -> PathBuf {
    if Path::new(path).exists() {
        return path.into();
    }
    for var in ["CONDA_PREFIX", "PIXI_PREFIX"] {
        if let Ok(prefix) = std::env::var(var) {
            let resolved = Path::new(&prefix).join("share").join(format!("bitbots_model_{path}"));
            if resolved.exists() {
                tracing::info!("Resolved model path: {}", resolved.display());
                return resolved;
            }
            break;
        }
    }
    tracing::warn!("Model path '{path}' does not exist and could not be resolved via CONDA_PREFIX / PIXI_PREFIX");
    path.into()
}

/// `BITBOTS_VISION_FORCE_CPU` set (and not `0`): CPU inference only
fn cpu_forced() -> bool {
    std::env::var("BITBOTS_VISION_FORCE_CPU").is_ok_and(|v| !v.is_empty() && v != "0")
}

/// Loads the ONNX Runtime library of the environment once (the Bit-Bots build with the GPU execution providers)
fn init_runtime() {
    static INIT: Once = Once::new();
    INIT.call_once(|| {
        let library = std::env::var("ORT_DYLIB_PATH")
            .ok()
            .or_else(|| std::env::var("CONDA_PREFIX").ok().map(|p| format!("{p}/lib/libonnxruntime.so")));
        let builder = match library {
            Some(path) => ort::init_from(path),
            None => ort::init(),
        };
        if let Err(e) = builder.with_name("bitbots_vision").commit() {
            tracing::error!("Cannot initialize ONNX Runtime: {e}");
        }
    });
}

/// Thresholds of the postprocessing
#[derive(Debug, Clone, Default)]
pub struct Thresholds {
    pub class_conf: HashMap<String, f32>,
    pub default_conf: f32,
    pub line_mask: f32,
}

pub struct RfdetrModel {
    session: Session,
    class_names: Vec<String>,
    input_name: String,
    net_h: usize,
    net_w: usize,
    has_line_mask: bool,
}

/// Results of one image
#[derive(Debug, Default)]
pub struct Prediction {
    pub detections: HashMap<String, Vec<Candidate>>,
    pub line_mask: Option<MonoImage>,
}

fn session(onnx_file: &Path, providers: Vec<ExecutionProviderDispatch>) -> Result<Session> {
    Ok(Session::builder()?
        .with_intra_threads(1)?
        .with_optimization_level(GraphOptimizationLevel::Level3)?
        .with_execution_providers(providers)?
        .commit_from_file(onnx_file)?)
}

/// GPU execution providers in priority order (TensorRT, CUDA, WebGPU), those available in the loaded runtime
fn gpu_providers() -> Vec<ExecutionProviderDispatch> {
    let mut providers = Vec::new();
    let candidates: [(&str, Box<dyn ExecutionProvider>, ExecutionProviderDispatch); 3] = [
        (
            "TensorrtExecutionProvider",
            Box::new(TensorRTExecutionProvider::default()),
            TensorRTExecutionProvider::default().build().error_on_failure(),
        ),
        (
            "CUDAExecutionProvider",
            Box::new(CUDAExecutionProvider::default()),
            CUDAExecutionProvider::default().build().error_on_failure(),
        ),
        (
            "WebGpuExecutionProvider",
            Box::new(WebGPUExecutionProvider::default()),
            WebGPUExecutionProvider::default().build().error_on_failure(),
        ),
    ];
    for (name, provider, dispatch) in candidates {
        match provider.is_available() {
            Ok(true) => {
                tracing::info!("ONNX Runtime: registering {name}");
                providers.push(dispatch);
            }
            Ok(false) => tracing::debug!("ONNX Runtime: {name} not available"),
            Err(e) => tracing::warn!("{name} unavailable: {e}"),
        }
    }
    providers
}

impl RfdetrModel {
    /// Loads `<model_dir>/onnx/rfdetr.onnx` with the GPU providers, falling back to the CPU if the session cannot be
    /// created with them (a provider can also fail when it compiles the graph)
    pub fn load(model_dir: &Path) -> Result<Self> {
        init_runtime();
        let class_names = load_class_names(model_dir)?;
        let onnx_file = model_dir.join("onnx/rfdetr.onnx");
        if !onnx_file.exists() {
            bail!("ONNX model file not found: {}", onnx_file.display());
        }
        tracing::info!("Loading ONNX model: {}", onnx_file.display());
        let session = if cpu_forced() {
            tracing::warn!("BITBOTS_VISION_FORCE_CPU is set — forcing CPU-only inference");
            session(&onnx_file, Vec::new())?
        } else {
            match session(&onnx_file, gpu_providers()) {
                Ok(s) => s,
                Err(e) => {
                    tracing::error!("Session creation with GPU execution providers failed ({e}) — retrying CPU-only");
                    session(&onnx_file, Vec::new())?
                }
            }
        };
        let input = session.inputs.first().ok_or_else(|| anyhow!("RF-DETR model has no input"))?;
        let shape = input.input_type.tensor_shape().ok_or_else(|| anyhow!("RF-DETR input is not a tensor"))?;
        if shape.len() != 4 {
            bail!("Unexpected RF-DETR input rank {}", shape.len());
        }
        let (net_h, net_w) = (shape[2] as usize, shape[3] as usize);
        if net_h != 384 || net_w != 384 {
            tracing::warn!("RF-DETR model input is {net_h}x{net_w}, expected 384x384 — proceeding anyway");
        }
        let output_names: Vec<&str> = session.outputs.iter().map(|o| o.name.as_str()).collect();
        if !output_names.contains(&"dets") || !output_names.contains(&"labels") {
            bail!("RF-DETR model is missing a required 'dets' or 'labels' output");
        }
        let has_line_mask = output_names.contains(&"line_mask");
        if !has_line_mask {
            tracing::warn!("RF-DETR model has no 'line_mask' output — line segmentation will be empty");
        }
        tracing::info!(
            "Model loaded – input '{}' [1, 3, {net_h}, {net_w}], {} outputs (line_mask: {})",
            input.name,
            output_names.len(),
            if has_line_mask { "yes" } else { "no" }
        );
        Ok(Self { input_name: input.name.clone(), session, class_names, net_h, net_w, has_line_mask })
    }

    pub fn class_names(&self) -> &[String] {
        &self.class_names
    }

    /// Runs the network once on the image
    pub fn predict(&mut self, bgr: &BgrImage, thresholds: &Thresholds) -> Result<Prediction> {
        let input = processing::preprocess_image_rfdetr(bgr, self.net_h, self.net_w);
        let tensor = Tensor::from_array(([1usize, 3, self.net_h, self.net_w], input))?;
        let outputs = self.session.run(ort::inputs![self.input_name.as_str() => tensor])?;
        let (dets_shape, dets) = outputs["dets"].try_extract_tensor::<f32>()?;
        let (labels_shape, labels) = outputs["labels"].try_extract_tensor::<f32>()?;
        if dets_shape.len() < 3 || labels_shape.len() < 3 {
            bail!("Unexpected RF-DETR output tensor rank");
        }
        let detections = processing::postprocess_detections_rfdetr(
            dets,
            labels,
            dets_shape[1] as usize,
            labels_shape[2] as usize,
            &self.class_names,
            &thresholds.class_conf,
            thresholds.default_conf,
            bgr.height,
            bgr.width,
        );
        let line_mask = if self.has_line_mask {
            let (shape, logits) = outputs["line_mask"].try_extract_tensor::<f32>()?;
            if shape.len() == 4 {
                Some(processing::postprocess_line_mask_rfdetr(
                    logits,
                    shape[2] as usize,
                    shape[3] as usize,
                    thresholds.line_mask,
                    bgr.height,
                    bgr.width,
                ))
            } else {
                tracing::error!("Unexpected 'line_mask' output tensor rank");
                None
            }
        } else {
            None
        };
        Ok(Prediction { detections, line_mask })
    }
}
