export PATH=$PWD/target/release:$PATH BB_DOMAIN_ID=82 BB_ZENOH_CONNECT=tcp/127.0.0.1:17482
F=src/bitbots_misc/bitbots_parameter_blackboard/config
bb router --listen tcp/127.0.0.1:17482 > /dev/null 2>&1 &
sleep 0.5
bitbots_blackboard_server --params-file $F/fields/labor/config.yaml -p field.name:=labor > /dev/null 2>&1 &
bb topic pub /tf_static foxglove.FrameTransforms '{transforms: [{parent_frame_id: odom, child_frame_id: base_footprint, rotation: {w: 1}}]}' --latched > /dev/null 2>&1 &
python $B/pub_core.py lines $B/points.npy > /dev/null 2>&1 &
sleep 2
BB_RAYON_THREADS=$THREADS bitbots_localization --params-file $B/loc_params.yaml > $B/core_loc.log 2>&1 &
sleep 8
timeout 6 bb topic hz /pose_with_covariance | tail -1 &
python $B/cpu.py target/release/bitbots_localization 5 2>/dev/null || python $B/cpu.py bitbots_localization 5
wait
for n in bitbots_localiz bitbots_blackbo bb; do pkill -x $n; done
pgrep -af 'pub_core.py' | grep -v pgrep | awk '{print $1}' | xargs -r kill
