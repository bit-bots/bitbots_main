# bitbots_core

The core stack replaces ROS 2 (rclcpp/rclpy, rosidl, launch, ros2 CLI, rosbag2, RViz2, rqt) with a Rust runtime
on top of [zenoh](https://zenoh.io), protobuf messages and Python bindings. See `docs/migration.md` in the
repository root for the porting guide and the migration status.

| Crate / package | Purpose |
|---|---|
| `bitbots_msgs` (`src/bitbots_msgs`) | Protobuf interfaces, generated Rust types (prost) and Python classes (pyo3) |
| `bitbots_core` | Runtime: nodes, pub/sub, services, actions, clock, parameters, blackboard, tf, introspection, logging |
| `bitbots_params_derive` | `#[derive(Params)]` for statically declared parameter structs |
| `bitbots_core_py` | Python package `bitbots_core` (runtime bindings and `bitbots_core.msgs`) |
| `bitbots_cli` | `bb`: topics, nodes, graph, parameters, services, interfaces, MCAP record/play/info, router, launch |
| `bitbots_launch` | YAML launch files and process supervision |
| `bitbots_blackboard_server` | Global parameter blackboard (`/parameter_blackboard`) |
| `bitbots_web` | `bb-web`: web based introspection (rqt replacement) |
| `bitbots_viz` (`src/bitbots_misc/bitbots_viz`) | viser based 3D visualization (RViz2 replacement) |

## Building and running

```sh
pixi run build-core        # generates stubs, builds all crates, installs the Python bindings
pixi run test-core         # Rust and Python tests of the core stack
pixi run router            # zenoh router, needed for discovery between processes (like rmw_zenohd)
bb launch bitbots_localization localization.launch.yaml sim:=true
pixi run web               # http://localhost:8090
pixi run viz               # http://localhost:8080
```

Environment: `BB_DOMAIN_ID` (falls back to `ROS_DOMAIN_ID`), `BB_USE_SIM_TIME`, `BB_ZENOH_CONNECT` (router
endpoints, empty for in-process only), `BB_ZENOH_CONFIG` (custom zenoh config, must enable timestamping), `BB_LOG`.

## Design

**Transport.** Topics, services, actions and parameters are zenoh key expressions below `bb/<domain>/`
(see `names.rs`). Peers discover each other through the router and then communicate directly; the router
brokers between peers that are not directly connected. Every sample carries a small binary attachment with a
per-publisher sequence number, the wall time of sending, the header stamp and the publisher id
(`meta.rs`), so latency, age and losses can be measured without decoding.

**Messages.** The `.proto` files in `src/bitbots_msgs/proto` are the source of truth. They were converted from
the ROS interfaces (at the tag `ros2-migration-basis`), keeping comments, constants, defaults and fixed array
sizes as custom options. Types that visualization tools render natively are Foxglove schemas: tf
(`foxglove.FrameTransforms`), images, camera calibration, point clouds, scene updates (markers), grids (maps)
and logs. In Rust, messages are prost structs implementing `Msg` (`stamp_ns()`, `new()` with defaults).
In Python, the same Rust structs are exposed as classes with keyword constructors, `replace()`, `copy()`,
pickling and write-through views for nested fields and lists, so ROS-style mutation keeps working while
serialization stays in Rust.

**Time.** Node code gets time only from the node clock (`Clock`), which follows `/clock` with simulation time.
Sleeping, intervals and timeouts are clock operations. `clippy.toml` forbids raw OS time (`Instant::now`,
`SystemTime::now`, `tokio::time::sleep`, ...) outside the clock implementation and tooling.

**Execution and latency.**
- A node is one tokio task that `select!`s over subscriptions, timers, services and parameter changes. This
  is lock-free and keeps the processing order deterministic.
- CPU heavy work runs on rayon (`compute()`, or `block_in_place` + parallel iterators).
- Subscribers keep a bounded queue that drops the oldest sample, and decode only when the node takes a sample.
- Control-loop nodes can use `Qos::control()` (real-time transport priority, express sending),
  `--rt-priority` (SCHED_FIFO) and `--cpus` (pinning); the launch files pass these per node.
- Several nodes can share one process and context. They communicate through the same zenoh session
  without the network stack.

**Parameters.** Rust nodes declare a struct with `#[derive(Params)]` (defaults, descriptions, ranges, choices,
read-only via `#[param(...)]` and doc comments); Python nodes declare dataclasses with `param(...)` fields. Values
come from struct defaults, parameter files (ROS 2 style files are supported), overrides (`-p name:=value`) and
runtime updates through the parameter protocol (`bb param`, web UI, other nodes). Updates are validated and
delivered as a new struct (`ParamHandle::changed()`, `on_change` in Python). The blackboard node serves the
global configuration with the same protocol and accepts undeclared values.

**Introspection.** Every node publishes `bitbots_core.NodeStats` on `/introspection/stats`: per publisher rate and
bandwidth; per subscriber and source publisher rate, bandwidth, transport latency (send → receive), age (header
stamp → receive), losses (sequence gaps), queue drops and queueing time. Combined with the graph (liveliness
tokens) this gives the data flow between all nodes: `bb graph`, the web UI and recordings.

**Recording.** `bb record` writes MCAP with the `protobuf` encoding and one `FileDescriptorSet` schema per type.
Foxglove, Lichtblick and the official `mcap` tooling decode these files directly.

**Python execution model.** Three modes (`Node(name, mode=...)`): `threaded` (default) runs every subscription,
timer and service on its own thread, so data keeps flowing while a long callback runs; `single` runs all callbacks
on the thread calling `node.spin()` (like the rclpy single threaded executor); `async` runs callbacks (also
coroutines) on an asyncio loop that Rust wakes up, with awaitable subscriptions, tf lookups, service and action
calls and clock sleeps. Blocking calls release the GIL. Action server goals run in their own thread in all modes.
