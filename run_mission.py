#!/usr/bin/env python3
"""
Run an exploration mission with Spot.

    python3 run_mission.py [--length L --width W --start bottom-right --goals serpentine|frontier ...]

The arguments are those of spot_explorer.mission.run (python3 run_mission.py --help).
"""
import sys

from spot_explorer.mission.run import main

if __name__ == '__main__':
    sys.exit(0 if main() else 1)        # 1: the mission failed (tools/sim_missions.sh reads it)
