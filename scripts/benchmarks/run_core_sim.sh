# Sim + motion stack (core stack): CPU per node, HCM hop latency and real time factor while walking
export BB_DOMAIN_ID=94 BB_ZENOH_CONNECT=tcp/127.0.0.1:17494 PATH=$PWD/target/release:$PATH
bb router --listen tcp/127.0.0.1:17494 > /dev/null 2>&1 &
sleep 1
bb launch bitbots_bringup sim_motion.launch.yaml web:=true > $B/core_sim.log 2>&1 &
sleep 35
bb topic pub /cmd_vel geometry_msgs.Twist '{linear: {x: 0.15}}' -r 10 -t 60 > /dev/null 2>&1 &
sleep 5
python $B/probe_core.py 20 &
python $B/cpu.py 'bb router' 20 &
python $B/cpu_tree.py 'bb launch' 20
wait
kill -TERM $(jobs -p) 2>/dev/null; sleep 5
