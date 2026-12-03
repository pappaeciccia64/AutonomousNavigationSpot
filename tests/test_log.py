#!/usr/bin/env python3
"""
The mission log (records._TeeStream, missionLog switches) without the robot.

    python3 tests/test_log.py

  1. everything printed goes on screen and in the file, each file line with its time;
  2. a line written in pieces (print(..., end=''), flush in the middle) comes out whole, with
     one time stamp;
  3. a tag turned off in missionLog.LOG_ENABLED is not printed; EMERGENCY always is.
"""
import io
import os
import re
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))

from spot_explorer import missionLog as ML                           # noqa: E402
from spot_explorer import records                                    # noqa: E402

FAILS = []


def check(cond, msg):
    print(f"  [{'OK ' if cond else 'FAIL'}] {msg}")
    if not cond:
        FAILS.append(msg)


def run(writes):
    screen = io.StringIO()
    path = os.path.join(tempfile.mkdtemp(prefix='test_log_'), 'mission_log.txt')
    tee = records._TeeStream(screen, path)
    for w in writes:
        if w is None:
            tee.flush()
        else:
            tee.write(w)
    tee.flush()
    tee.close_file()
    return screen.getvalue(), open(path).read()


def main():
    print("== everything on ==")
    scr, fil = run(["[CRUISE] Plan 1\n", "[GAIT] plain\n", "  row of a table\n"])
    check(scr == "[CRUISE] Plan 1\n[GAIT] plain\n  row of a table\n", "screen: every line")
    stamped = fil.splitlines()
    check(len(stamped) == 3 and all(re.match(r'\d\d:\d\d:\d\d\.\d{3} ', l) for l in stamped),
          "file: every line with its time")

    print("== a line in pieces ==")
    scr, fil = run(["[MAP DOWNLOAD] Downloading", None, "... done\n"])
    check(scr == "[MAP DOWNLOAD] Downloading... done\n", f"screen: one line ({scr!r})")
    check(len(fil.splitlines()) == 1 and fil.count(':') >= 2 and fil.rstrip().endswith('done'),
          f"file: one line, one time stamp ({fil!r})")

    print("== switches (missionLog.LOG_ENABLED) ==")
    out, real = io.StringIO(), sys.stdout
    was = ML.LOG_ENABLED.get('GAIT'), ML.LOG_ENABLED.get('EMERGENCY')
    ML.LOG_ENABLED['GAIT'] = ML.LOG_ENABLED['EMERGENCY'] = False
    try:
        sys.stdout = out
        ML.log('GAIT', "plain")
        ML.log('CRUISE', "Plan 1")
        ML.log('EMERGENCY', "Robot sitting")
    finally:
        sys.stdout = real
        for tag, v in zip(('GAIT', 'EMERGENCY'), was):
            if v is None:
                ML.LOG_ENABLED.pop(tag, None)
            else:
                ML.LOG_ENABLED[tag] = v
    check(out.getvalue() == "[CRUISE] Plan 1\n[EMERGENCY] Robot sitting\n",
          f"GAIT off not printed, CRUISE printed, EMERGENCY always ({out.getvalue()!r})")

    print(f"\n{'ALL OK' if not FAILS else f'{len(FAILS)} FAILED: ' + '; '.join(FAILS)}")
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
