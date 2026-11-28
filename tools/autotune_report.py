#!/usr/bin/env python3
"""Print a one-screen summary of an autotune report (the .json the node writes).

  python3 tools/autotune_report.py ~/.ros/mobility_autotune/autotune_gazebo_*.json
  python3 tools/autotune_report.py            # newest report in ~/.ros/mobility_autotune
"""
import glob
import json
import os
import sys

files = sys.argv[1:] or sorted(glob.glob(os.path.expanduser(
    "~/.ros/mobility_autotune/*.json")))[-1:]
for f in files:
    r = json.load(open(f))
    print(f"## {os.path.basename(f)}: {r['summary']}")
    print(f"   domain {r['domain']}, apply {r['apply']}, verify {r['verify']}; gains left "
          f"active: {sorted(r['gains_active']) or 'none'}")
    for j, x in r["joints"].items():
        m, g, mt = x["model"] or {}, x["gains"] or {}, x["metrics"]
        model = (f"K {m['K']:6.2f} tau {m['tau'] * 1e3:4.0f} ms delay {m['theta'] * 1e3:3.0f} ms "
                 f"R2 {m['r2']:.2f}") if m else "no model"
        gains = (f"kp {g.get('kp', 0):.3g} ki {g.get('ki', 0):.3g} kd {g.get('kd', 0):.3g} "
                 f"kv {g.get('kv', 0):.3g} kr {g.get('kr', 0):.3g}") if x["accepted"] else ""
        v = mt.get("verified")
        ver = {True: "verified", False: "VERIFY FAILED", None: ""}.get(v, str(v))
        why = "" if x["accepted"] else "; ".join(x["reasons"])[:90]
        print(f"   {j:9s} {'ACCEPT' if x['accepted'] else 'reject'} {model} | {gains} {ver} {why}")
    for t, e in r["events"]:
        if "fight" in e or "duplicate" in e or "ABORT" in e:
            print(f"   ! {e[:120]}")
