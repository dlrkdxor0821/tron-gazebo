#!/bin/bash
# Kill the whole process group of every running tron2 launch. Exit 1 if anything survives.
pgids() { ps -eo pgid=,args= | awk '$2 ~ /python3$/ && $3 ~ /bin\/ros2$|lib\/tron2_gz\// && /tron2_gz/ {print $1} $2=="gz" && /tron2_gz\/worlds/ {print $1} $2 ~ /rviz2$/ && /tron2_rviz/ {print $1} /^ *[0-9]+ \/opt\/ros\/.*(parameter_bridge|robot_state_publisher) .*launch_params/ && ENVIRON["ALL"]=="1" {print $1}' | sort -u; }
for sig in TERM KILL; do
  for g in $(pgids); do kill -$sig -- -"$g" 2>/dev/null; done
  for _ in $(seq 20); do [ -z "$(pgids)" ] && exit 0; sleep 0.5; done
done
echo "still running:" >&2; pgids >&2; exit 1
