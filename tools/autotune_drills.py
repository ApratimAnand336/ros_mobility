#!/usr/bin/env python3
"""Fault drills for the autotuner on the full ROS graph (validation level L3).

Each drill launches `autotune:=true` in a domain, injects one fault at a time and checks
the outcome in the run's JSON report:

  estop_during_id    e-stop while identifying     -> abort, nothing applied
  estop_after_apply  e-stop after gains applied   -> abort, every applied joint rolled back
  adapter_killed     the domain adapter is killed -> abort (stale feedback), nothing left

  python3 tools/autotune_drills.py                 # mock domain
  python3 tools/autotune_drills.py --domain mock --out /tmp/drills

Needs the workspace built and sourced (install/setup.bash). Uses its own ROS_DOMAIN_ID.
Faults fire at a time after launch, or (after-apply drill) as soon as the log shows the
gains were applied.
"""
import argparse
import glob
import json
import os
import signal
import subprocess
import sys
import tempfile
import time

HERE = os.path.dirname(os.path.abspath(__file__))
WS = os.path.dirname(HERE)
ADAPTER = {"mock": "mobility_hw/mock_adapter", "real": "mobility_hw/can_adapter"}


def run(name, domain, out, trigger, fault_cmd, domain_id):
    """trigger: seconds after launch (number) or a log line to wait for (string)."""
    os.makedirs(out, exist_ok=True)
    params = os.path.join(out, f"{name}.yaml")
    with open(params, "w") as f:
        f.write(f"autotune:\n  ros__parameters:\n    output_dir: {out}/{name}\n")
    env = (f"source /opt/ros/jazzy/setup.bash && source {WS}/install/setup.bash && "
           f"export ROS_DOMAIN_ID={domain_id}")
    log_path = os.path.join(out, f"{name}.log")
    log = open(log_path, "w")
    p = subprocess.Popen(["bash", "-c", f"{env} && exec ros2 launch mobility_bringup "
                          f"mobility.launch.py domain:={domain} autotune:=true "
                          f"extra_params:={params}"],
                         stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    t0, fired = time.time(), False
    while p.poll() is None and time.time() - t0 < 120:
        due = (time.time() - t0 > trigger) if isinstance(trigger, (int, float)) else \
            trigger in open(log_path).read()
        if not fired and due:
            subprocess.run(["bash", "-c", f"{env} && {fault_cmd}"], capture_output=True,
                           timeout=30)
            fired = True
        time.sleep(0.2)
    if p.poll() is None:
        os.killpg(p.pid, signal.SIGINT)
        p.wait(15)
    reports = sorted(glob.glob(os.path.join(out, name, "*.json")))
    if not reports:
        return False, "no report written"
    r = json.load(open(reports[-1]))
    ok = r["summary"].startswith("aborted") and not r["gains_active"]
    txt = open(log_path).read()
    if isinstance(trigger, str):          # the fault must have hit after the apply
        ok &= "rolling back" in txt
    return ok, (f"{r['summary']}; gains left applied: {sorted(r['gains_active']) or 'none'}"
                + ("; rolled back" if "rolling back" in txt else ""))


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--domain", default="mock", choices=sorted(ADAPTER))
    ap.add_argument("--out", default=tempfile.mkdtemp(prefix="autotune_drills_"))
    ap.add_argument("--domain-id", type=int, default=78)
    a = ap.parse_args()
    estop = "ros2 topic pub --once /mobility/estop std_msgs/msg/Bool '{data: true}'"
    drills = [("estop_during_id", 7, estop),
              ("estop_after_apply", "applied gains on", estop),   # wait for the apply
              ("adapter_killed", 7, f"pkill -INT -f '{ADAPTER[a.domain]}'")]
    all_ok = True
    for name, t, cmd in drills:
        ok, what = run(name, a.domain, a.out, t, cmd, a.domain_id)
        all_ok &= ok
        print(f"{name:18s} {'PASS' if ok else 'FAIL'}  {what}")
    print(f"logs and reports in {a.out}")
    sys.exit(0 if all_ok else 1)


if __name__ == "__main__":
    main()
