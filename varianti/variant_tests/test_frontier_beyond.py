#!/usr/bin/env python3
"""
The frontier_beyond variant without the robot: on the lattice of tests/test_frontier.py (seen up
to x = 2 m), the frontier goal moves from the frontier node into the unseen, at most BEYOND_M,
along the direction of the robot; off, the frontier node.

    python3 varianti/variant_tests/test_frontier_beyond.py
"""
import os
import sys

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))    # varianti/
ROOT = os.path.dirname(HERE)
sys.path[:0] = [HERE, ROOT, os.path.join(ROOT, 'tests')]

import frontier_beyond                                  # noqa: E402
import test_frontier as T                               # noqa: E402
from spot_explorer.mission import frontier              # noqa: E402

FAILS = []


def check(cond, msg):
    print(f"  [{'OK ' if cond else 'FAIL'}] {msg}")
    if not cond:
        FAILS.append(msg)


def goal(on):
    prm, ids = T.lattice()
    off = frontier_beyond.apply() if on else (lambda: None)
    try:
        c = frontier.FrontierRules(T.FakeEnv(), prm).choose((0.0, 0.0), T.FakeMap(), start_node=ids[(0, 0)])
    finally:
        off()
    return c


def main():
    c0, c1 = goal(False), goal(True)
    check(c0 is not None and abs(c0.node_xy[0] - 1.5) < 1e-9, f"off: the frontier node ({c0.node_xy if c0 else None})")
    check(c1 is not None and 1.5 < c1.node_xy[0] <= 1.5 + frontier_beyond.BEYOND_M + 1e-9,
          f"on: up to {frontier_beyond.BEYOND_M} m beyond it, into the unseen ({c1.node_xy if c1 else None})")
    check(c1 is not None and c0 is not None and c1.length == c0.length, "the cost of the way stays the frontier node's")
    print(f"\n{'ALL OK' if not FAILS else f'{len(FAILS)} FAILED: ' + '; '.join(FAILS)}")
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
