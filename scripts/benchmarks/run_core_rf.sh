export PATH=$PWD/target/release:$PATH BB_DOMAIN_ID=84 BB_ZENOH_CONNECT=tcp/127.0.0.1:17484
bb router --listen tcp/127.0.0.1:17484 > /dev/null 2>&1 &
sleep 0.5
python $B/pub_core.py robots > /dev/null 2>&1 &
sleep 1
PYTHONPATH=src/bitbots_world_model/bitbots_robot_filter python -m bitbots_robot_filter.filter --params-file src/bitbots_world_model/bitbots_robot_filter/config/params.yaml > $B/core_rf.log 2>&1 &
sleep 6
timeout 6 bb topic hz /robots_relative_filtered | tail -1 &
python $B/cpu.py bitbots_robot_filter.filter 6
python $B/cpu.py 'pub_core.py robots' 6
wait
pkill -x bb
