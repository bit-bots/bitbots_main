# bitbots_msgs

Message, service and action definitions of the Hamburg Bit-Bots (protobuf, `proto/`), including the Foxglove schemas
used for transforms, images, point clouds, markers and maps. `build.rs` generates the Rust types (prost) and, with the
`python` feature, the Python classes of `bitbots_core.msgs`; `pixi run msgs` generates the Python modules and stubs.
