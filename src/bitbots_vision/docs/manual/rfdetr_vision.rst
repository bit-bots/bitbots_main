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

Inference engine
----------------

The inference is based on `ggml <https://github.com/ggml-org/ggml>`__, which provides the model format (GGUF), the
memory management, and the access to the devices. There are two implementations of the model, which share the
``RfdetrEngine`` interface:

* The **Vulkan engine** (``vulkan_engine.cpp``) is used on GPUs. It consists of kernels (``src/shaders``) that are
  written for this model. A kernel covers multiple operations, e.g. a linear layer with its bias, activation, scale, and
  residual. This reduces the number of dispatches and memory accesses compared to the generic operations of ggml.
  All commands are recorded once, so there is almost no work for the CPU per image.
* The **graph engine** (``graph_engine.cpp``) uses the generic operations of ggml. It runs on the CPU, where it is much
  slower than intended for a robot, and it serves as the reference for the results of the Vulkan engine.

The first usable GPU is selected automatically. If a GPU causes an error during the startup, e.g. because its kernels don't
support the dimensions of the model, this error is logged and the CPU is used as a last resort. The selected
device is logged at startup. The results of an image are dropped with an error if its inference fails.

The node stops with an error if the model can't be loaded. This happens if the file is missing, if its metadata, tensors, and
classes don't match each other, or if the CPU fails as well. The same applies if ``model.path`` is changed to such a model
while the node is running.

Image input
~~~~~~~~~~~

The Vulkan engine reads the pixels directly from the memory of the ROS message, so the CPU neither converts nor copies them.
The first kernel (``preprocess.comp``) resizes and normalizes the image, and splits it into patches. It supports the
encodings ``bgr8``, ``rgb8``, ``bgra8`` and ``rgba8``. Other encodings are converted on the CPU first, which is reported by a
warning.

The device needs access to the memory of the message (``VK_EXT_external_memory_host``). It is expensive to grant this, so the
subscription receives all images in the same message (``ReusedImageStrategy``), and it is only done again if its memory
changed. Therefore, the message must not be used after the callback. If a device doesn't support this, every image is copied
once. The node logs which of both is the case with the first image.

The middleware still copies the image while it receives the message.

The graph engine does the same conversion on the CPU (``PatchPreprocessor``).

Precision
~~~~~~~~~

The weights are not quantized. They keep the half precision of the training export. The intermediate results are also
stored with half precision, but all sums are accumulated with full precision. This is important: the results become
visibly worse if a device accumulates with half precision, or if it truncates values instead of rounding them.

Matrix multiplications
~~~~~~~~~~~~~~~~~~~~~~

Most of the time is spent in matrix multiplications, so their shaders exist in multiple variants. The best one is
selected based on the capabilities of the device:

* ``VK_NV_cooperative_matrix2``: matrix cores of NVIDIA GPUs with recent drivers. The matrices are distributed among a
  whole workgroup, and the driver loads them directly into the registers. This also makes the softmax of the attention much
  faster. Layers that are too small for it use the next variant.
* ``VK_KHR_cooperative_matrix``: matrix cores of other current GPUs and drivers
* ``VK_NV_cooperative_matrix``: older extension with the same purpose, intended for the drivers of older JetPack versions
  It uses separate shaders and a different memory layout, see below.
* Plain compute shaders with half precision inputs for other GPUs
* Plain compute shaders with full precision for GPUs that can store half precision floats, but not calculate with them.
  They are slower, but not less accurate.

GPUs that can't even store half precision floats are ignored by ggml, so the CPU is used if there is no other one.

Memory layout
~~~~~~~~~~~~~

Matrices are stored row by row by default. The variant for ``VK_NV_cooperative_matrix`` stores them as panels instead, see
``matrix_index`` in ``common.glsl``. A tile of a cooperative matrix is a consecutive block of memory with this layout, so the
shaders (``linear_panels.comp`` and ``attention_panels.comp``) load it directly from the buffer without staging it in shared
memory. This is much faster on a Jetson: the size of the shared memory limits how many workgroups run at the same time, and
its GPU depends on many of them to hide the latency of the memory. The accuracy is the same.

Changes to ggml
~~~~~~~~~~~~~~~

A copy of ggml is located in ``src/lib/ggml`` and managed with ``git include``. It is built as a part of this package
(see ``cmake/ggml.cmake``) and therefore ignored by colcon.

It contains changes that do not exist in the upstream repository. They add an interface to the Vulkan backend that allows
to run our own kernels as a pre-recorded program (see ``ggml-vulkan.h``). They also make the built-in operations of the
Vulkan backend optional, because we don't use them and they require to build a shader compiler.
``git include diff src/lib/ggml`` shows these changes.

Everything that is not needed for our build was removed from this copy, e.g. the other backends, the built-in shaders of the
Vulkan backend, the examples, and the CPU architectures other than x86 and ARM.

``git include switch src/lib/ggml <commit>`` updates ggml and merges our changes. It reports conflicts for removed files that
were changed upstream, and adds them again. The following command removes all files that did not exist before the update:

.. code-block:: bash

    git diff --cached --name-only --diff-filter=A -- src/lib/ggml | xargs git rm -fq

This includes files that are new in the upstream repository. If the build reports that one of them is missing, restore it from
the upstream repository. Resolve the remaining conflicts, and run the tests and ``rfdetr_benchmark`` before committing.

Debugging
~~~~~~~~~

These environment variables influence the engine:

* ``BITBOTS_VISION_DEVICE``: name of the device, e.g. ``CPU`` or ``Vulkan0``. There is no fallback to other devices.
* ``BITBOTS_VISION_KERNELS``: variant of the matrix multiplication (``cm2``, ``khr``, ``nv``, ``fp16`` or
  ``fp32``)
* ``GGML_VK_PROGRAM_TIMINGS``: enables measurements of every kernel, which are printed by the benchmark

The benchmark measures the speed on the current machine and compares the results with the CPU. Use it to check a new
device, driver, or model:

.. code-block:: bash

    ros2 run bitbots_vision rfdetr_benchmark <model.gguf> <image> [device]

The clock of a GPU depends on its load and has a large influence on the results. On a Jetson, select the
intended power mode and run ``jetson_clocks`` before measuring.

After the shaders were changed or the shader cache was deleted, the driver on a Jetson keeps compiling in the background for a
while. This occupies a CPU core, but it stops on its own. Wait for it before measuring the CPU load.

Performance under load
~~~~~~~~~~~~~~~~~~~~~~

The vision processes one image at a time, and only the most recent image waits for it. This leads to two different situations:

* If processing an image takes less time than the interval of the camera, every image is processed immediately.
* If it takes longer, there is always a waiting image. The latency suddenly increases by about half of this interval, even if
  the processing is only slightly slower. The waiting image is replaced by newer ones, so some images are dropped, but the
  latency does not grow any further.

Therefore, the latency is not the inverse of the frame rate, and there should be some margin to the interval of the camera.

Other programs that use the GPU have the largest influence on a Jetson, because the vision has to wait for their work. Load on
some of the CPU cores and memory traffic matter much less, but the vision slows down if all cores are occupied. Keep this in
mind before moving other networks to the GPU.

Model
-----

The ``model.path`` parameter points to a GGUF file, or to a directory that contains it as ``gguf/rfdetr.gguf``, like
our model packages. Everything that is needed is part of this file, including the names of the classes.

The file is created from the ONNX export of the training and its ``model_config.yaml``, which lists the detection classes
in the order of the output channels of the model:

.. code-block:: bash

    pixi exec -s python=3.12 -s numpy -s onnx -s gguf -s pyyaml \
        python src/bitbots_vision/scripts/convert_rfdetr_onnx_to_gguf.py <model_dir> <output.gguf>

The script and the engine only support the model variant that we currently use, but not other sizes of RF-DETR with a
different structure. Unsupported models are rejected, see above.

The RF-DETR model currently in use has no team-color information, so all detected robots are published with
an "unknown" team. A class name that the vision node never queries by name (e.g. ``unknown``, the
model's background/no-object sink) simply accumulates internally and is never published. Detected obstacles
are likewise not currently published by ``VisionNode`` -- the class exists in the model but has no wired-up
topic yet.

Code structure
--------------

* ``VisionNode`` (``vision_node.cpp``) handles the parameters and publishes ROS messages.
* ``RfdetrHandler`` connects the engine with the postprocessing.
* ``image_message`` provides access to the pixels of ROS messages, and reuses their memory.
* ``rfdetr_processing`` contains the pre- and postprocessing as pure functions.
* ``RfdetrEngine`` is the interface of the engines, see above.
* ``RfdetrModel`` loads and validates the GGUF file.
