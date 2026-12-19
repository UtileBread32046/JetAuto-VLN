#!/usr/bin/env bash
# Compatibility wrapper. Camera lifecycle is owned by start_robot.sh.
# Keeping a single implementation prevents independent USB resets and duplicate
# camera containers from racing with the supervisor.
set -u
exec /home/ubuntu/start_robot.sh camera-heal "$@"
