# Benchmarks: ROS 2 originals vs. core stack ports

Run inside the pixi environment from the repository root, with `B=scripts/benchmarks` (the scripts write logs into
`$B`). The ROS 2 variants need the old ROS build in `install/`; the original robot filter source is taken from
`main` (`git show main:src/bitbots_world_model/bitbots_robot_filter/bitbots_robot_filter/filter.py > $B/orig_rf/orig_filter.py`).

- `gen_points.py`: synthetic line point cloud seen from a known pose on the `labor` field
- `run_{ros,core}_loc.sh`: localization with `loc_params.yaml`; prints the achieved rate and the CPU usage
  (`THREADS` sets the rayon pool of the Rust node)
- `run_{ros,core}_rf.sh`: robot filter with a high rate robot detection input
- `attr.py`: cost of message construction and field access in Python
- `run_{core,ros}_sim.sh`: MuJoCo sim with the motion stack while walking; prints the CPU usage of every launched
  node (`cpu_tree.py`), the HCM hop latency (`walking_motor_goals` -> `joint_command`, matched by stamp) and the real
  time factor (`probe_{core,ros}.py`). The ROS variant needs the original stack built from `main` in a separate
  worktree `$W` (`git worktree add $W main`, then `colcon build` there) and uses `ros_sim_motion.launch`.
