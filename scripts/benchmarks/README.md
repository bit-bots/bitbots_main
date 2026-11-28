# Benchmarks: ROS 2 originals vs. core stack ports

Run inside the pixi environment from the repository root, with `B=scripts/benchmarks` (the scripts write logs into
`$B`). The ROS 2 variants run the originals from the tag `ros2-migration-basis` and need its ROS 2 environment: check
it out in a worktree `$W` (`git worktree add $W ros2-migration-basis`), build it there (`pixi run build`) and run the
`run_ros_*.sh` scripts inside that environment (`pixi run --manifest-path $W/pixi.toml bash ...`). The original robot
filter source is taken from the tag (`git show ros2-migration-basis:src/bitbots_world_model/bitbots_robot_filter/bitbots_robot_filter/filter.py > $B/orig_rf/orig_filter.py`).

- `gen_points.py`: synthetic line point cloud seen from a known pose on the `labor` field
- `run_{ros,core}_loc.sh`: localization with `loc_params.yaml`; prints the achieved rate and the CPU usage
  (`THREADS` sets the rayon pool of the Rust node)
- `run_{ros,core}_rf.sh`: robot filter with a high rate robot detection input
- `attr.py`: cost of message construction and field access in Python
- `run_{core,ros}_sim.sh`: MuJoCo sim with the motion stack while walking; prints the CPU usage of every launched
  node (`cpu_tree.py`), the HCM hop latency (`walking_motor_goals` -> `joint_command`, matched by stamp) and the real
  time factor (`probe_{core,ros}.py`). The ROS variant uses the worktree `$W` described above and `ros_sim_motion.launch`.
