export ROS_DOMAIN_ID=81
F=src/bitbots_misc/bitbots_parameter_blackboard/config
ros2 run rmw_zenoh_cpp rmw_zenohd > $B/ros_zenohd.log 2>&1 &
sleep 2
ros2 run demo_nodes_cpp parameter_blackboard --ros-args --params-file $F/fields/labor/config.yaml -p field.name:=labor > /dev/null 2>&1 &
ros2 run tf2_ros static_transform_publisher --frame-id odom --child-frame-id base_footprint > /dev/null 2>&1 &
python $B/pub_ros.py lines $B/points.npy > /dev/null 2>&1 &
sleep 3
install/bitbots_localization/lib/bitbots_localization/localization --ros-args -r __node:=bitbots_localization --params-file $B/loc_params.yaml > $B/ros_loc.log 2>&1 &
sleep 10
timeout 12 ros2 topic hz /pose_with_covariance 2>&1 | grep 'average rate' | tail -1 &
python $B/cpu.py install/bitbots_localization/lib/bitbots_localization/localization 10
wait
