#!/bin/bash
# Fresh sim -> verify -> shut down. ./test.sh [sit/stand cycles] [extra launch args]
cd "$(dirname "$(readlink -f "$0")")" || exit 1
source env.sh
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-77}
cycles=${1:-3}; shift
./stop.sh || exit 1
mkdir -p results
setsid ./run.sh gui:=false "$@" > results/sim.log 2>&1 < /dev/null &
trap ./stop.sh EXIT
timeout 600 python3 verify.py "$cycles"
