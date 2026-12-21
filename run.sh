#!/bin/bash
# ./run.sh [nav] [gui:=false ...]   nav = obstacle world + SLAM + Nav2
source "$(dirname "$(readlink -f "$0")")/env.sh"
if pgrep -f '^[^ ]*python3 [^ ]*/ros2 launch tron2_gz' >/dev/null; then echo "sim already running: ./stop.sh first" >&2; exit 1; fi
launch=tron2.launch.py
if [ "$1" = nav ]; then launch=nav.launch.py; shift; fi
exec ros2 launch tron2_gz "$launch" "$@"
