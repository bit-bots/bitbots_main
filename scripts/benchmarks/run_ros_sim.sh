# Sim + motion stack (original ROS 2 build from main in $W): same measurements as run_core_sim.sh
source $W/install/setup.bash
export ROS_DOMAIN_ID=84
ros2 run rmw_zenoh_cpp rmw_zenohd > /dev/null 2>&1 &
sleep 2
ros2 launch $B/ros_sim_motion.launch > $B/ros_sim.log 2>&1 &
sleep 35
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.15}}' > /dev/null 2>&1 &
sleep 5
python $B/probe_ros.py 20 &
python $B/cpu.py rmw_zenohd 20 &
python $B/cpu_tree.py 'ros2 launch' 20
wait
kill -TERM $(jobs -p) 2>/dev/null; sleep 5
