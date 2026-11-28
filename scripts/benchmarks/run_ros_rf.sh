export ROS_DOMAIN_ID=83
ros2 run rmw_zenoh_cpp rmw_zenohd > /dev/null 2>&1 &
sleep 2
python $B/pub_ros.py robots > /dev/null 2>&1 &
sleep 1
python -c "import sys; sys.path.insert(0, \"$B/orig_rf\"); import orig_filter; orig_filter.main()" --ros-args -r __node:=bitbots_robot_filter --params-file src/bitbots_world_model/bitbots_robot_filter/config/params.yaml > $B/ros_rf.log 2>&1 &
sleep 6
timeout 8 ros2 topic hz /robots_relative_filtered 2>&1 | grep 'average rate' | tail -1 &
python $B/cpu.py orig_filter 6
python $B/cpu.py 'pub_ros.py robots' 6
wait
