# bitbots_localization

Particle filter based self localization on the soccer field (Rust, `bitbots_core`).

The filter matches the projected field line points (`foxglove.PointCloud`) and optionally goal posts against
occupancy maps of the field (`bitbots_parameter_blackboard/config/fields/<field>/*.png`) and fuses them with
the odometry from tf. Scoring and the motion model run in parallel on all cores (rayon).

- Parameters: `src/params.rs` (descriptions and bounds), values in `config/config.yaml`.
  Inspect and change them at runtime with `bb param list /bitbots_localization`.
- Inputs: line point cloud, goal posts, `initialpose`, tf `odom -> base_footprint`.
- Outputs: tf `map -> odom` and `map -> localization_raw`, `pose_with_covariance`, and (debug)
  particles as `foxglove.SceneUpdate`, measurement ratings as colored `foxglove.PointCloud`, the map as
  latched `foxglove.Grid` on `field/map`.
- Services: `reset_localization` (`bitbots_localization.ResetFilter`), `pause_localization`.

Launch: `bb launch bitbots_localization localization.launch.yaml sim:=true`
