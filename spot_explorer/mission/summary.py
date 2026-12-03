"""Switches and end-of-mission summary: diagnostics only, never raises to the caller."""
import os
import json

from spot_explorer.robot import motion
from spot_explorer.mission import planning_cycle
from spot_explorer.mission import exploration
from spot_explorer.mission import travel
from spot_explorer.perception import geometry
from spot_explorer.perception import slopes
from spot_explorer.perception import spot_grid


from spot_explorer import config as P
from spot_explorer.records import MISSION_STATS, MISSION_CTX
from spot_explorer.robot.errors import optional
from spot_explorer import missionLog as ML



# =========================================================================
# Switches and summary -- diagnostics only: no robot decision depends on these
# functions, and they never raise to the caller (a failing log must not stop or alter
# a movement). Logs and statistics live in records.py.
# =========================================================================


def mission_switches():
    """
    The switches that change how the mission works, with their current value. They go to
    the log ([CONFIG] SWITCHES) and to mission_summary.json, so after a test it is known
    which settings each mission ran with (for on/off comparisons).
    """
    return {
        'config.MISSION_GRAPH_SAMPLING': P.MISSION_GRAPH_SAMPLING,
        'planning_cycle.PLAN_PERIOD_S': planning_cycle.PLAN_PERIOD_S,
        'exploration.Mission': exploration.Mission.__name__,   # a variant may replace it
        'travel.GRAPHNAV_MIN_WAY_M': travel.GRAPHNAV_MIN_WAY_M,
        'config.GRAPHNAV_SHORTCUTS': P.GRAPHNAV_SHORTCUTS,
        'config.GRAPHNAV_ARRIVAL_HEADING': P.GRAPHNAV_ARRIVAL_HEADING,
        'config.WP0_FIDUCIAL_CORRECTION': P.WP0_FIDUCIAL_CORRECTION,
        'config.GRAPHNAV_SDK_LOOP_CLOSURE': P.GRAPHNAV_SDK_LOOP_CLOSURE,
        'config.GRAPHNAV_SDK_LOOP_BUDGET_FINAL_S': P.GRAPHNAV_SDK_LOOP_BUDGET_FINAL_S,
        'config.SAVE_SCAN_BUNDLES': P.SAVE_SCAN_BUNDLES,
        'config.SAVE_EXTRA_LAYERS': list(P.SAVE_EXTRA_LAYERS),
        'config.SAVE_BLOCK_PHOTOS': P.SAVE_BLOCK_PHOTOS,
        'motion.DISABLE_FOOT_OBSTACLE_AVOIDANCE_DEFAULT': motion.DISABLE_FOOT_OBSTACLE_AVOIDANCE_DEFAULT,
        'slopes.ARC_BODY_EXTENSION_M': slopes.ARC_BODY_EXTENSION_M,
        'geometry.ROBOT_CLEARANCE_AIR_M': geometry.ROBOT_CLEARANCE_AIR_M,
        'geometry.PLAN_CLEARANCE_EXTRA_M': geometry.PLAN_CLEARANCE_EXTRA_M,
        'config.BATTERY_RETURN_PCT': P.BATTERY_RETURN_PCT,
    }


def _emit_mission_summary_once():
    """Print and save the mission summary only once. Called both at the end of a normal
    mission and by main() in a finally block, so it comes out even if the mission ends
    with an exception or because control was taken back."""
    if MISSION_CTX.get('summary_done') or MISSION_CTX.get('prm') is None:
        return
    MISSION_CTX['summary_done'] = True
    if not planning_cycle.BUNDLE_SAVER.drain():
        ML.summary_bundles_still_being_written()
    with optional("[LOG] mission summary"):
        prm = MISSION_CTX['prm']
        prm.print_mission_summary()
        total_gait = sum(MISSION_STATS['gait_tier_counts'].values())
        ML.summary_mission_stats()
        ML.summary_gait_tier_distribution_total(total_gait)
        for tier, count in MISSION_STATS['gait_tier_counts'].items():
            pct = (100.0 * count / total_gait) if total_gait > 0 else 0.0
            ML.summary_line(tier, count, pct)
        ML.summary_total_replans_replan_count()
        # --- The continuous motion and the cells ---
        ML.summary_cruises_and_cells()
        ML.summary_goals_excluded_mission_goals()
        tot_r = MISSION_STATS['prm_refresh'] + MISSION_STATS['prm_refresh_skipped']
        ML.summary_prm_edge_refreshes_prm(tot_r)
        ML.summary_falls_falls_got_up()
        ML.summary_graphnav_moves_successful_graphnav()
        ML.summary_odometry_drift_drift_samples()
        ML.summary_spot_loop_closure_sdk()
        ML.summary_graphnav_re_anchorings_robot()
        lg_main = MISSION_CTX.get('local_grid')
        lg_trk = getattr(MISSION_CTX.get('tracker'), '_local_grid', None)
        ML.summary_scans_discarded_layers_missing(lg_main, lg_trk)
        ML.summary_scan_bundles_saved_scan()
        if MISSION_CTX.get('battery') is not None:
            ML.summary_battery()
        times = MISSION_STATS['time_s']
        if times:
            tot = sum(times.values())
            ML.summary_timing_breakdown_measured_time(tot)
            for phase, sec in sorted(times.items(), key=lambda kv: -kv[1]):
                ML.summary_timing_line(phase, sec, tot)
        ML.summary_timing_line_2()

        folder = MISSION_CTX.get('log_folder')
        if folder:
            summary = {
                'prm': prm.get_mission_summary_dict(),
                'mission_stats': {k: v for k, v in MISSION_STATS.items()},
                'lateral_slope_cost_multiplier': slopes.LATERAL_SLOPE_COST_MULTIPLIER,
                'slope_threshold': slopes.SLOPE_THRESHOLD,
                'near_threshold_margin_fraction': slopes.NEAR_THRESHOLD_MARGIN_FRACTION,
                'slope_baseline_m': slopes.SLOPE_BASELINE_M,
                'lateral_slice_half_width_m': slopes.LATERAL_SLICE_HALF_WIDTH_M,
                'min_arc_sample_fraction': slopes.MIN_ARC_SAMPLE_FRACTION,
                'terrain_valid_min': spot_grid.TERRAIN_VALID_MIN,
                'goal_reached_tolerance_m': P.GOAL_REACHED_TOLERANCE_M,
                'switches': mission_switches(),
                'start_fiducial': MISSION_CTX.get('start_fiducial'),
            }
            mg = getattr(prm, 'mission_graph', None)
            if mg is not None:
                summary['graph'] = mg.describe()
            with open(os.path.join(folder, 'mission_summary.json'), 'w', encoding='utf-8') as f:
                json.dump(summary, f, indent=2, default=str)
