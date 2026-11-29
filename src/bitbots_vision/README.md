Bit-Bots Vision
===============

[![CodeFactor](https://www.codefactor.io/repository/github/bit-bots/bitbots_vision/badge)](https://www.codefactor.io/repository/github/bit-bots/bitbots_vision)
&nbsp;&nbsp;
&nbsp;&nbsp;
[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](LICENSE)

This is the vision package of the Hamburg Bit-Bots (Rust, ported from the former C++ ROS 2 node).

Inference runs with ONNX Runtime, loaded at runtime from the pixi environment (the Bit-Bots build with the GPU
execution providers): TensorRT, CUDA or WebGPU if available, otherwise the CPU (`BITBOTS_VISION_FORCE_CPU=1` forces
the CPU). The image processing of OpenCV (bilinear resize, sigmoid, filling of boxes, debug drawing) is reimplemented;
`tests/golden` compares the resize with OpenCV.

    bb launch bitbots_vision vision.launch.yaml [sim:=true] [debug:=true]

Inputs: the camera image (`foxglove.RawImage`, `bgr8`/`rgb8`/`bgra8`/`rgba8`/`mono8`). Outputs: balls, robots and goal
posts (`soccer_vision_2d_msgs`), the line mask and the debug image (`foxglove.RawImage`).

The vision is able to detect balls, goal posts, obstacles, and robots, and detects field lines, using a single RF-DETR ONNX model with separate detection and segmentation heads.

For further information and getting started, see the documentation of this package at our website: [docs.bit-bots.de](https://docs.bit-bots.de/package/bitbots_vision/latest/index.html)

An earlier version of this pipeline is presented in our paper [An Open Source Vision Pipeline Approach for RoboCup Humanoid Soccer](https://robocup.informatik.uni-hamburg.de/wp-content/uploads/2019/06/vision_paper.pdf).
When you use this pipeline or parts of it, please cite it.
```
@inproceedings{vision2019,
author={Fiedler, Niklas and Brandt, Hendrik and Gutsche, Jan and Vahl, Florian and Hagge, Jonas and Bestmann, Marc},
year={2019},
title={An Open Source Vision Pipeline Approach for RoboCup Humanoid Soccer},
booktitle={RoboCup 2019: Robot World Cup XXIII},
note = {Accepted},
organization={Springer}
}
```
