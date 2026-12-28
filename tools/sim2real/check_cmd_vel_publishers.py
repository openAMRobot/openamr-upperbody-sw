#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""PB-NAV-01 (as asked by the platform-sw code owners): exactly ONE node publishes /cmd_vel in the simulated bringup.
docs/sim_to_real_protocol.md, section 2a.

Reads `ros2 topic info <topic> -v` (default /cmd_vel) repeatedly for a window after the bringup has settled and passes only if, in EVERY
sample, the publisher count is exactly 1 and, with --expect-node, that publisher is the named node (full name, e.g. /collision_monitor).
A moment with two publishers, or with none, is a FAIL: the window exists to catch a publisher that comes and goes.

It changes nothing and sends nothing. More than one publisher is a finding for the platform-sw code owners; this script does not fix it.
Exit 0 PASS, 1 FAIL, 2 could not read the topic info (no ROS, command failed): never a PASS.
"""
import argparse
import json
import re
import subprocess
import sys
import time


def parse_topic_info(text):
    """Publishers of `ros2 topic info -v` output: [{"node": "/ns/name", "type": ...}], and the 'Publisher count' line if present."""
    count = None
    m = re.search(r"^Publisher count:\s*(\d+)", text, re.M)
    if m:
        count = int(m.group(1))
    publishers = []
    for block in re.split(r"\n\s*\n", text):
        if not re.search(r"^Endpoint type:\s*PUBLISHER", block, re.M):
            continue
        name = re.search(r"^Node name:\s*(\S+)", block, re.M)
        ns = re.search(r"^Node namespace:\s*(\S+)", block, re.M)
        typ = re.search(r"^Topic type:\s*(\S+)", block, re.M)
        if name:
            n = (ns.group(1) if ns else "/").rstrip("/") + "/" + name.group(1)
            publishers.append({"node": n if n.startswith("/") else "/" + n, "type": typ.group(1) if typ else None})
    return {"publisher_count_line": count, "publishers": publishers}


def evaluate(samples, expect_node=None):
    """samples: list of parse_topic_info results. Returns (verdict, reasons). PASS only if every sample has exactly one publisher
    (and it is expect_node when given) and the 'Publisher count' line agrees with the blocks."""
    if not samples:
        return "ERROR", ["no sample"]
    reasons = []
    for i, s in enumerate(samples):
        n = len(s["publishers"])
        if s["publisher_count_line"] is not None and s["publisher_count_line"] != n:
            reasons.append(f"sample {i}: 'Publisher count: {s['publisher_count_line']}' but {n} publisher blocks")
        if n != 1:
            reasons.append(f"sample {i}: {n} publishers ({', '.join(p['node'] for p in s['publishers']) or 'none'})")
        elif expect_node and s["publishers"][0]["node"] != expect_node:
            reasons.append(f"sample {i}: publisher is {s['publishers'][0]['node']}, expected {expect_node}")
    return ("FAIL" if reasons else "PASS"), reasons


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--topic", default="/cmd_vel")
    p.add_argument("--expect-node", default=None, help="full node name of the one publisher, e.g. /collision_monitor")
    p.add_argument("--settle-s", type=float, default=0.0, help="wait this long before the first sample (the bringup settles)")
    p.add_argument("--window-s", type=float, default=10.0, help="sample for this long")
    p.add_argument("--period-s", type=float, default=2.0)
    p.add_argument("--out", default=None, help="write the raw samples and the verdict as JSON")
    a = p.parse_args(argv)
    time.sleep(a.settle_s)
    samples, raw, end = [], [], time.time() + a.window_s
    while True:
        try:
            r = subprocess.run(["ros2", "topic", "info", a.topic, "-v"], capture_output=True, text=True, timeout=60)
        except (OSError, subprocess.TimeoutExpired) as e:
            print(f"ERROR: could not run ros2 topic info: {e}", file=sys.stderr)
            return 2
        if r.returncode != 0:
            print(f"ERROR: ros2 topic info exit {r.returncode}: {r.stderr.strip()[-300:]}", file=sys.stderr)
            return 2
        raw.append(r.stdout)
        samples.append(parse_topic_info(r.stdout))
        if time.time() >= end:
            break
        time.sleep(a.period_s)
    verdict, reasons = evaluate(samples, a.expect_node)
    result = {"topic": a.topic, "expect_node": a.expect_node, "verdict": verdict, "reasons": reasons, "samples": len(samples),
              "publishers_seen": sorted({pp["node"] for s in samples for pp in s["publishers"]})}
    print(json.dumps(result, indent=1))
    if a.out:
        json.dump({**result, "raw": raw}, open(a.out, "w"), indent=1)
    return 0 if verdict == "PASS" else 1


if __name__ == "__main__":
    sys.exit(main())
