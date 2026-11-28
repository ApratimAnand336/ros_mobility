#!/bin/bash
# Sequential headless lockstep runs; summary in $WORK/batch.txt
cd "$(dirname "$0")"; export WORK=${WORK:-$HOME/ros_mobility/log/autotune_tests/unity/work}; mkdir -p $WORK
run() { tag=$1; fps=$2; shift 2
  FPS=$fps LAUNCH="$*" ./run_lockstep_test.sh $tag "" ${RUNS:-400} > $WORK/$tag.out 2>&1
  { echo "=== $tag fps=$fps : $*"
    grep -a "LOCKSTEP [0-9.]*x" $WORK/$tag.unity.log | tail -1 | sed 's/.*LOCKSTEP/  unity: LOCKSTEP/'
    grep -aE "RESULT|^\[scripted_drive-[0-9]+\] [a-z_]+ +[0-9]" $WORK/$tag.ros.log | sed 's/^\[scripted_drive-[0-9]*\] /  /'
    grep -aE "\[autotune\]" $WORK/$tag.ros.log | grep -aiE "result|verified|refused|rolled|accept|delay|K=|tau|R2|gains|FAIL|PASS" | tail -25 | sed 's/^.*\[autotune\]: /  at: /'
  } >> $WORK/batch.txt; }
: > $WORK/batch.txt
run z10a 10 lockstep:=true demo:=true
run z10b 10 lockstep:=true demo:=true
run z30  30 lockstep:=true demo:=true
run rov10 10 lockstep:=true link:=rover demo:=true
run rnow10 10 lockstep:=true link:=rover_now demo:=true
export ROSTIME=650 RUNS=700; run atrov10 10 lockstep:=true link:=rover autotune:=true
echo BATCH DONE >> $WORK/batch.txt
