#!/usr/bin/env bash
# Stop the tmux session and any leftover simulator processes.
# Patterns are anchored to the start of the process command line so they never
# match a shell whose command merely mentions "gz sim" or "mavproxy".
SESSION="${SESSION:-usv}"
tmux kill-session -t "$SESSION" 2>/dev/null && echo "killed tmux session $SESSION"
pkill -f '^gz sim( |$)' 2>/dev/null && echo "stopped gz sim"
pkill -x ardurover 2>/dev/null && echo "stopped ardurover"
pkill -f '^[^ ]*python[0-9.]* [^ ]*mavproxy\.py' 2>/dev/null && echo "stopped mavproxy"
# gz sim servers sometimes ignore SIGTERM (e.g. after a physics blow-up):
# give them a few seconds, then force-kill so they don't eat CPU in the background.
for _ in 1 2 3 4 5; do pgrep -f '^gz sim( |$)' >/dev/null || break; sleep 1; done
pkill -9 -f '^gz sim( |$)' 2>/dev/null && echo "force-killed stuck gz sim"
exit 0
