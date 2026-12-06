#!/bin/bash
# Usage: run_sim.sh <world.wbt> <controller.py> <sim_seconds> <logfile> [fast|realtime|pause]
# Starts the extern controller(s), then Webots on the virtual display, waits for them.
# If the world contains a robot named "evaluator", tools/evaluator.py is attached to it.
WORLD=$1; CTRL=$2; DUR=$3; LOG=$4; MODE=${5:-fast}
HERE=$(cd "$(dirname "$0")" && pwd)
export USER=user LANG=C.UTF-8 DISPLAY=:99 WEBOTS_HOME=/opt/webots PATH=/home/user/project/venv/bin:$PATH
export SIM_DURATION=$DUR LOG_EVERY=${LOG_EVERY:-2} PATH_OUT=$LOG.path
(cd "$(dirname "$CTRL")" && exec $WEBOTS_HOME/webots-controller --robot-name=vehicle "$(basename "$CTRL")") > "$LOG" 2>&1 &
CPID=$!
if grep -q '"evaluator"' "$WORLD"; then
  (cd "$HERE" && exec $WEBOTS_HOME/webots-controller --robot-name=evaluator evaluator.py) > "$LOG.eval" 2>&1 &
  EPID=$!
fi
EXTRA=""; [ "$MODE" = fast ] && EXTRA="--no-rendering --minimize"; [ "$MODE" = fastview ] && MODE=fast
$WEBOTS_HOME/webots --mode=$MODE --batch --stdout --stderr $EXTRA "$WORLD" > "$LOG.webots" 2>&1 &
WPID=$!
wait $CPID; [ -n "$EPID" ] && wait $EPID; sleep 2; kill $WPID 2>/dev/null; wait $WPID 2>/dev/null
grep -hE '^t=|^\[|DONE|Traceback|Error' "$LOG" | grep -vE 'USER|libdriver|libautomobile'
[ -n "$EPID" ] && grep -h -A30 'EVAL\|Traceback' "$LOG.eval" | grep -v USER
