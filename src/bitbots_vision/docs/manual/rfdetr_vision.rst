RF-DETR-based Vision
=====================

Description
-----------

The Bit-Bots vision uses `RF-DETR <https://github.com/roboflow/rf-detr>`__, a transformer-based, NMS-free
object detector, for detecting balls, goal posts, obstacles, and robots. Unlike the previous YOEO-based
pipeline, the object-detection and line-segmentation heads are two separate outputs of the same RF-DETR model
rather than a single combined network: field lines come from the model's own learned line-segmentation head,
not a classical color-based heuristic. The head outputs a low-resolution probability map, which is resized to
the original image resolution and thresholded to produce the line mask. Any region covered by a detected ball,
robot, or goal post is additionally painted out of the line mask as a safety net against the segmentation head
misclassifying part of an object as a line.

FP16 model exports
-------------------

RF-DETR ONNX exports are available with either fp32 or fp16 internal weights; both keep the same float32
input/output tensor contract (only internal weights differ), so no ``RfdetrHandler`` code needs to change to
use one -- just place whichever variant's ``.onnx`` file you want at ``<model_dir>/onnx/rfdetr.onnx``. (This
does not apply to ``TensorRtHandler``, which always builds its engine from the fp32 export and lets TensorRT
decide FP16 usage per layer -- see below.)

Inference backends
-------------------

Two inference backends implement the same ``RfdetrHandlerInterface``. ``VisionNode`` prefers the TensorRT
backend when it was compiled in and falls back to the ONNX Runtime backend otherwise; the backend in use is
logged at startup:

* ``RfdetrHandler`` (``rfdetr_handler.hpp``/``.cpp``) -- ONNX Runtime, always built. Execution providers are
  tried in priority order: TensorRT → CUDA → WebGPU → CPU (always available as fallback). This is the portable
  backend used on the x86 dev environment and on any robot without a build-time-detected TensorRT install.
  If creating the session with the GPU execution providers fails, they are first retried with the model
  converted to float32 in memory (``onnx_float16_conversion.hpp``/``.cpp``) before falling back to the CPU. Our
  exports compute in float16 internally, which some GPU providers cannot run on every device (e.g. WebGPU on
  GPUs without shader-f16 support, such as NVIDIA Pascal cards).
* ``TensorRtHandler`` (``tensorrt_handler.hpp``/``.cpp``) -- native TensorRT (``nvinfer1``/``nvonnxparser``),
  bypassing ONNX Runtime entirely. Only compiled in, and preferred at runtime, when TensorRT + CUDA are found
  at build time (see "TensorRT backend" below). Targets the TensorRT 8.x shipped with JetPack 5. It uses the
  binding-index API (``getBindingIndex``, ``enqueueV2``), which is deprecated since TensorRT 8.5 and removed in
  TensorRT 10, so moving to a newer JetPack requires porting it to the named-tensor API.

Both backends share the same pure, unit-tested pre/postprocessing math in ``rfdetr_processing.hpp``/``.cpp``
(direct resize + ImageNet normalization in; softmax + per-class confidence threshold + box decoding for
detections; sigmoid + resize + threshold for the line mask; ``suppress_candidates`` for painting
detected-object regions out of the line mask) -- only model I/O plumbing differs between them. RF-DETR is
NMS-free, so neither backend runs NMS.

TensorRT backend
~~~~~~~~~~~~~~~~~

``CMakeLists.txt`` searches for TensorRT (``NvInfer.h`` / ``libnvinfer.so`` / ``libnvonnxparser.so``) and CUDA
(``cuda_runtime_api.h`` / ``libcudart.so``) the same way it searches for ONNX Runtime -- a manual
``find_path``/``find_library``, since neither ships an official CMake config package on JetPack. If found,
``TensorRtHandler`` is compiled in and ``VisionNode`` prefers it; if not (e.g. the x86 dev environment), only
``RfdetrHandler`` is built and nothing else about the build changes. If ``TensorRtHandler`` is compiled in but
fails to load at runtime (e.g. the engine cannot be built), ``VisionNode`` logs the error and falls back to
``RfdetrHandler`` with a warning, so a TensorRT problem costs speed rather than all vision output. If no backend
can be loaded at all, the node keeps running but publishes nothing and repeatedly logs an error saying so.

On first construction for a given model directory, ``TensorRtHandler`` builds a TensorRT engine from
``<model_dir>/onnx/rfdetr.onnx`` and caches it as
``$XDG_CACHE_HOME/bitbots_vision/tensorrt/<model_dir name>/rfdetr_trt<tensorrt version>_r<build revision>.engine``
(``~/.cache`` if ``XDG_CACHE_HOME`` is unset) -- this can take several minutes on a Jetson. The cache lives
outside the model directory because that is part of the Pixi environment, which Pixi wipes whenever it
reinstalls it.
Subsequent runs load the cached engine directly, which is much faster. The cache is rebuilt automatically if
the ``.onnx`` file is newer than the cached engine, or if the cached engine cannot be read or deserialized. The
cache is written to a temporary file that is then renamed into place, so an interrupted write never leaves a
truncated engine behind. If the cache directory cannot be written, a warning is logged and the engine is rebuilt
on every start. Because the file name encodes the TensorRT version and the
engine build revision (``kEngineBuildRevision`` in ``tensorrt_handler.cpp``, to be incremented whenever the
build settings change), stale engines are never loaded. A TensorRT engine is also tied to the GPU it was built
on -- delete the cached engine to force a rebuild after a driver upgrade or a GPU swap. After the first frame,
inference is captured into a CUDA graph and replayed, which avoids the launch overhead of enqueueing every
layer each frame. FP16 is enabled automatically whenever the platform supports it
(``IBuilder::platformHasFastFp16()``, true on the Jetson Xavier/Orin targets); TensorRT decides per-layer
whether FP16 or FP32 is used.

**LayerNormalization decomposition**: the RF-DETR export uses an ONNX opset in which PyTorch emits
``LayerNormalization`` as a single op. TensorRT only gained an importer for it in TensorRT 8.6, so the older
parser on JetPack 5 rejects the model. Before parsing, ``TensorRtHandler`` therefore rewrites
every such node into primitive ops (``onnx_layernorm_decomposition.hpp``/``.cpp``), see "ONNX model rewriting"
below. Like the ONNX op, the decomposition computes in float32 (float16 inputs are cast and the result is cast
back). In FP16 engines the variance computation of each decomposed LayerNormalization is kept in FP32
(``onnx_rewrite::is_precision_sensitive_layer``): in FP16 it breaks the detections, while pinning more of the
decomposition only costs speed without measurably improving accuracy. The LayerNormalizations of the
line-segmentation head are the exception and stay entirely in FP16: pinning them costs measurable time per
frame without changing the line mask or the detections.
``test_onnx_layernorm_decomposition`` checks the rewrite against ONNX Runtime's native op.

If the backend doesn't build or misbehaves on a robot, the error messages are logged verbosely (including
ONNX parser errors and CUDA error strings) to aid debugging, and the ONNX Runtime backend takes over (see
above).

**Jetson header collision gotcha**: apt-installed TensorRT on JetPack dumps its headers into
``/usr/include/<arch>-linux-gnu`` -- the *same* directory as the system's own glibc headers, which are for a
different/older glibc than the one the pixi/conda-forge cross-compiler's libstdc++ was built against. The
TensorRT/CUDA include directories are therefore added via ``target_compile_options(... -idirafter ...)``
rather than ``target_include_directories()`` (which would emit ``-I``/``-isystem``, both searched *before* the
compiler's own bundled sysroot). ``-idirafter`` is only consulted as a last resort, after the compiler's
built-in system directories, so the toolchain's own glibc headers still win for anything that exists in both
places, and only TensorRT/CUDA-specific headers (found nowhere else) fall through to that directory. Getting
this wrong manifests as build failures deep inside ``<mutex>``/``<memory>`` (e.g. "'__PTHREAD_SPINS' was not
declared in this scope") in *any* translation unit in this target, not just ones touching TensorRT -- a
surprising failure mode if you don't know to look for it.

ONNX model rewriting
--------------------

Both the float32 conversion and the LayerNormalization decomposition modify the serialized model in memory
before it is loaded. An ``.onnx`` file is a serialized protobuf message, so they parse it with C++ classes
generated at build time from ``proto/onnx-ml.proto``, a vendored copy of the official ONNX schema (see the
notes at the top of that file before updating it).

Model directory layout
-----------------------

The model directory (pointed at by the ``model.path`` parameter) must contain:

::

 <model_dir>/
     onnx/
         rfdetr.onnx
     model_config.yaml

``model_config.yaml`` lists the detection classes in the exact order matching the model's output channels:

::

    detection:
      classes:
        - ball
        - goalpost
        - obstacle
        - robot
        - unknown

The RF-DETR model currently in use has no team-color information, so all detected robots are published with
an "unknown" team. A class name that the vision node never queries by name (e.g. ``unknown`` above, the
model's background/no-object sink) simply accumulates internally and is never published. Detected obstacles
are likewise not currently published by ``VisionNode`` -- the class exists in the model but has no wired-up
topic yet.

Code structure
--------------

* ``RfdetrHandlerInterface`` (``rfdetr_handler_interface.hpp``) is the common interface both backends
  implement; ``RfdetrConfig`` (``rfdetr_config.hpp``) is the config type shared by both.
* ``RfdetrHandler`` / ``TensorRtHandler`` -- see "Inference backends" above.
* ``rfdetr_processing.hpp``/``.cpp`` -- shared pure pre/postprocessing math, see above.
* ``VisionNode`` (``vision_node.cpp``) wires the above together (choosing the backend via
  ``#ifdef BITBOTS_VISION_HAS_TENSORRT``) and publishes ROS messages.
