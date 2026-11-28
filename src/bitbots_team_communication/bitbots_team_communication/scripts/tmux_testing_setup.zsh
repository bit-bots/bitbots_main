#!/usr/bin/env zsh

session="TeamComm"

run_tmux_session() {
  session_running="$(tmux list-sessions | grep $session)"

  if [[ -z "$session_running" ]]; then
    tmux new-session -d -s "$session"

    # window/pane setup
    tmux rename-window -t "$session:0" "Launch"
    tmux new-window -t "$session:1" -n "Test"
    tmux split-window -h

    # run required launch files in order
    tmux send-keys -t "$session:Launch" "pixi run -e default bb launch bitbots_team_communication team_comm_standalone.launch.yaml" Enter

    # start test publisher/subscriber
    tmux send-keys -t "$session:Test.left" "pixi run -e default python $script_dir/test_team_comm.py" Enter
    tmux send-keys -t "$session:Test.right" "pixi run -e default python $script_dir/show_team_comm.py" Enter
  fi

  tmux attach-session -t "$session:Test"
}

kill_tmux_session() {
  tmux kill_session "$session"
}

trap kill_session INT

script_dir="${0:A:h}"
cd "$script_dir"
run_tmux_session
