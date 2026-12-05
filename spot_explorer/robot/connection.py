"""Connection to the robot (SDK, login, lease, state) and E-Stop; the robot position in the
VISION frame."""
import os

import bosdyn.client
import bosdyn.client.lease
import bosdyn.client.util
import numpy as np
from bosdyn.api import estop_pb2
from bosdyn.client.estop import EstopClient, EstopEndpoint, EstopKeepAlive
from bosdyn.client.frame_helpers import BODY_FRAME_NAME, VISION_FRAME_NAME, get_a_tform_b
from bosdyn.client.recording import GraphNavRecordingServiceClient
from bosdyn.client.robot_state import RobotStateClient

from spot_explorer import missionLog as ML


def getPosition(robot_state_client):
    robot_state = robot_state_client.get_robot_state()
    transforms_snapshot = robot_state.kinematic_state.transforms_snapshot
    vision_tform_body = get_a_tform_b(transforms_snapshot, VISION_FRAME_NAME, BODY_FRAME_NAME)

    return vision_tform_body.position.x, vision_tform_body.position.y, vision_tform_body.position.z, vision_tform_body.rotation


def yaw_of(q):
    """Yaw (rad) of a quaternion with attributes w, x, y, z: the heading in the VISION frame."""
    return float(np.arctan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y ** 2 + q.z ** 2)))


def setLogInfo(options):
    bosdyn.client.util.setup_logging(options.verbose)
    # Simulation (run_mission.py --sim, spot_explorer/sim/robot.py): the simulated robot, the
    # same four values as below; no login, no time sync, no lease to hold.
    if getattr(options, 'sim', None) is not None:
        from spot_explorer.sim import robot as sim_robot
        robot = sim_robot.connect(options.sim)
        lease_client = robot.ensure_client(bosdyn.client.lease.LeaseClient.default_service_name)
        robot_state_client = robot.ensure_client(RobotStateClient.default_service_name)
        client_metadata = GraphNavRecordingServiceClient.make_client_metadata(
            session_name='simulation', client_username=robot._current_user,
            client_id='RecordingClient', client_type='Python SDK')
        return robot, lease_client, robot_state_client, client_metadata
    sdk = bosdyn.client.create_standard_sdk(options.name)
    robot = sdk.create_robot(options.hostname)
    bosdyn.client.util.authenticate(robot)
    robot.time_sync.wait_for_sync()
    lease_client = robot.ensure_client(bosdyn.client.lease.LeaseClient.default_service_name)
    robot_state_client = robot.ensure_client(RobotStateClient.default_service_name)
    session_name = options.recording_session_name
    if session_name == '':
        session_name = os.path.basename(
            '/Users/gianmariagennai/Documents/Unifi/Magistrale/spot/autowalk/TestAuto'
        )
    user_name = options.recording_user_name
    if user_name == '':
        user_name = robot._current_user
    client_metadata = GraphNavRecordingServiceClient.make_client_metadata(
        session_name=session_name,
        client_username=user_name,
        client_id='RecordingClient',
        client_type='Python SDK',
    )
    return robot, lease_client, robot_state_client, client_metadata

class SimpleEstop:
    """
    Software E-Stop without a UI. On creation it registers and lets the robot move;
    stop() stops it, allow() releases it.
    """

    def __init__(self, robot, name='simple_estop'):
        # The simulated robot has no E-Stop service: stop() and allow() only print.
        self.keepalive = None
        if getattr(robot, 'is_sim', False):
            ML.connection_ok_stop_needed_simulated_robot(name)
            return
        self.estop_client = robot.ensure_client(EstopClient.default_service_name)
        self.endpoint = EstopEndpoint(self.estop_client, name, estop_timeout=9.0)
        self.endpoint.force_simple_setup()
        self.keepalive = EstopKeepAlive(self.endpoint)
        self.keepalive.allow()
        ML.connection_ok_stop_activated_released(name)

    def stop(self):
        """Engage the E-Stop: the robot stops at once."""
        if self.keepalive is not None:
            self.keepalive.stop()
        ML.connection_estop_robot_stopped()

    def allow(self):
        """Release the E-Stop: the robot may move."""
        if self.keepalive is not None:
            self.keepalive.allow()
        ML.connection_estop_robot_free_move()

    def release(self):
        """End of the mission, robot already sitting with the motors off: our endpoint leaves
        the robot's E-Stop configuration, so the robot is again as we found it. Otherwise it
        stays E-Stopped by an endpoint nobody answers for, and the tablet cannot power it on."""
        if self.keepalive is None:      # simulated robot: nothing to remove
            return
        self.keepalive.shutdown()
        clear_estop_config(self.estop_client)
        ML.connection_estop_removed()


def clear_estop_config(estop_client):
    """Empty E-Stop configuration on the robot (no endpoint): as found before the mission."""
    estop_client.set_config(estop_pb2.EstopConfig(), estop_client.get_config().unique_id)
