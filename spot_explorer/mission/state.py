"""
state.py -- the running state of a mission that outlives a single attempt.

One object per mission (MissionArea.state, created with the area): the goal source and the
attempts read and write it, the planning thread reads it. Each field starts empty and says
who sets it.
"""


class MissionState:
    def __init__(self):
        # The goal source (FrontierMission / SerpentineMission sets them at the start)
        self.goal_rules = None          # its rules (choose, refuse, goal_area): the next goal while walking
        self.on_chained_visit = None    # its callback for a goal done while walking (GraphNav waypoint)
        self.chain_choice = None        # the last goal taken while walking (travel.Choice), None = the one chosen
        self.attempt_fail_why = None    # why the last attempt failed, for the log

        # Hand-off: an attempt ended with the robot still walking towards the next goal
        self.moving_pc = None           # its motion.PathCommand, stopped or replaced by the next command
        self.moving_track = None        # (recorder, target, ids) of the trajectory still recording
        self.handoff_t = None           # when the last command before the hand-off was sent

        # Gait in cruise (attempt_cruise.CruiseSteps._cruise_gait): carried over the hand-offs
        self.gait_tier = None           # terrain level of the parameters in use
        self.gait_params = None         # their mobility parameters (motion.select_mobility_params)
        self.gait_hint = None           # locomotion_hint in use (AUTO / CRAWL)
        self.gait_hint_since = None     # since when the plans ask for another hint
        self.gait_down_since = None     # since when the plans ask for a lighter level

        # Where the robot went
        self.traveled_arcs = []         # (ax, ay, bx, by) walked in cruise since the last GraphNav trip: the retreat
        self.graphnav_trail = []        # breadcrumb waypoints (map_recording.graphnav_drop_breadcrumb)
        self.loc_key = None             # last GraphNav localization state logged (localization)
