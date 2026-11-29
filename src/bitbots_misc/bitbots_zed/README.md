# bitbots_zed

Camera driver for the ZED camera of the robots. It replaces the ZED ROS wrapper for what the stack used of it: the left
rectified image (`zed/zed_node/rgb/image_rect_color`, `bgra8`) and its calibration
(`zed/zed_node/rgb/camera_info`). Depth, tracking and the camera IMU are not used.

The node loads the [C API of the ZED SDK](https://github.com/stereolabs/zed-c-api) at runtime. It builds without the
SDK, so only the robot needs it.

## Setup on the robot

The ZED SDK has to be installed. Its C API is a separate library that has to be built once, **from the tag that matches
the installed SDK version**, with the compiler of the system (not in a pixi environment):

```bash
git clone --branch v<SDK major.minor> https://github.com/stereolabs/zed-c-api
cd zed-c-api && mkdir build && cd build
cmake .. -DCMAKE_BUILD_TYPE=Release && make -j && sudo make install
```

This installs `libsl_zed_c.so` to the library directory of the SDK, where the node looks for it (parameter `library`).

## Supported SDK versions

The parameters for opening the camera are a C struct whose layout changes between SDK releases. The driver only accepts
the releases listed in `SUPPORTED_SDK` (`src/ffi.rs`) and stops with an error for any other one.

To add a release: add its tag to the call of `tests/golden/generate.py` (see there), adapt the structs and
`SUPPORTED_SDK` until `cargo test -p bitbots_zed` passes.

## Testing

The tests compare the structs and constants with the headers of the C API. Opening a real camera can only be tested on a
robot:

```bash
pixi run -e robot bb launch bitbots_zed zed_camera.launch.yaml
```

The node does not move the robot. Check the images with `bb topic hz /zed/zed_node/rgb/image_rect_color` or in the
visualization.
