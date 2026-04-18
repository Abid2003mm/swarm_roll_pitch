import rclpy
import threading
import time
import math
import numpy as np
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy

from px4_msgs.msg import (
    OffboardControlMode,
    TrajectorySetpoint,
    VehicleCommand,
    VehicleLocalPosition,
)

# ---------------------------------------------------------------------------
# Competition constants
# ---------------------------------------------------------------------------

NUM_DRONES = 3
FORMATION_SPACING_M = 5.0
TAKEOFF_ALT_NED = -15.0

# Demo angles from competition examples
DEMO_PITCH_DEG = -10.0
DEMO_ROLL_DEG = 10.0

HOLD_DURATION_S = 3.0
STABILISE_PAUSE_S = 5.0
SETPOINT_RATE_HZ = 10.0
ARRIVAL_TOL_M = 0.5
ARRIVAL_TIMEOUT_S = 30.0
POSITION_WAIT_TIMEOUT_S = 20.0


# ---------------------------------------------------------------------------
# Rotation helpers
# ---------------------------------------------------------------------------

def rot_x(angle_deg: float) -> np.ndarray:
    """Rotation about X-axis (roll axis in NED)."""
    a = math.radians(angle_deg)
    return np.array([
        [1.0, 0.0, 0.0],
        [0.0, math.cos(a), -math.sin(a)],
        [0.0, math.sin(a),  math.cos(a)],
    ])


def rot_y(angle_deg: float) -> np.ndarray:
    """Rotation about Y-axis (pitch axis in NED)."""
    a = math.radians(angle_deg)
    return np.array([
        [ math.cos(a), 0.0, math.sin(a)],
        [0.0,          1.0, 0.0],
        [-math.sin(a), 0.0, math.cos(a)],
    ])


def apply_pitch_roll(
    center: np.ndarray,
    offsets: list[np.ndarray],
    pitch_deg: float,
    roll_deg: float,
) -> list[np.ndarray]:
    """
    Rotate each drone offset around swarm center.
    Center remains fixed.
    """
    rotation = rot_y(pitch_deg) @ rot_x(roll_deg)
    return [center + (rotation @ offset) for offset in offsets]


# ---------------------------------------------------------------------------
# Main node
# ---------------------------------------------------------------------------

class PitchRollMissionNode(Node):
    def __init__(self):
        super().__init__('pitch_roll_mission')

        # Publishers QoS (PX4 inputs)
        pub_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        # Subscribers QoS (PX4 outputs)
        sub_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        # ------------------------------------------------------------------
        # Publishers
        # ------------------------------------------------------------------
        self._occ_pubs = [
            self.create_publisher(
                OffboardControlMode,
                '/fmu/in/offboard_control_mode',
                pub_qos,
            ),
            self.create_publisher(
                OffboardControlMode,
                '/px4_1/fmu/in/offboard_control_mode',
                pub_qos,
            ),
            self.create_publisher(
                OffboardControlMode,
                '/px4_2/fmu/in/offboard_control_mode',
                pub_qos,
            ),
        ]

        self._traj_pubs = [
            self.create_publisher(
                TrajectorySetpoint,
                '/fmu/in/trajectory_setpoint',
                pub_qos,
            ),
            self.create_publisher(
                TrajectorySetpoint,
                '/px4_1/fmu/in/trajectory_setpoint',
                pub_qos,
            ),
            self.create_publisher(
                TrajectorySetpoint,
                '/px4_2/fmu/in/trajectory_setpoint',
                pub_qos,
            ),
        ]

        self._cmd_pubs = [
            self.create_publisher(
                VehicleCommand,
                '/fmu/in/vehicle_command',
                pub_qos,
            ),
            self.create_publisher(
                VehicleCommand,
                '/px4_1/fmu/in/vehicle_command',
                pub_qos,
            ),
            self.create_publisher(
                VehicleCommand,
                '/px4_2/fmu/in/vehicle_command',
                pub_qos,
            ),
        ]

        # ------------------------------------------------------------------
        # Subscribers
        # ------------------------------------------------------------------
        self._local_pos = [None, None, None]

        self.create_subscription(
            VehicleLocalPosition,
            '/fmu/out/vehicle_local_position',
            lambda msg, i=0: self._pos_cb(msg, i),
            sub_qos,
        )
        self.create_subscription(
            VehicleLocalPosition,
            '/px4_1/fmu/out/vehicle_local_position',
            lambda msg, i=1: self._pos_cb(msg, i),
            sub_qos,
        )
        self.create_subscription(
            VehicleLocalPosition,
            '/px4_2/fmu/out/vehicle_local_position',
            lambda msg, i=2: self._pos_cb(msg, i),
            sub_qos,
        )

        # ------------------------------------------------------------------
        # Per-drone target setpoints
        # ------------------------------------------------------------------
        self._targets: list[np.ndarray] = [
            np.array([0.0, 0.0, TAKEOFF_ALT_NED], dtype=float)
            for _ in range(NUM_DRONES)
        ]
        self._target_lock = threading.Lock()

        # Heartbeat + setpoint timer
        timer_period = 1.0 / SETPOINT_RATE_HZ
        self._timer = self.create_timer(timer_period, self._timer_cb)

        # Mission thread
        self._mission_thread = threading.Thread(
            target=self._run_mission,
            daemon=True,
        )
        self._mission_thread.start()

    # ----------------------------------------------------------------------
    # Callbacks
    # ----------------------------------------------------------------------

    def _pos_cb(self, msg: VehicleLocalPosition, drone_idx: int):
        self._local_pos[drone_idx] = msg

    def _timer_cb(self):
        occ = OffboardControlMode()
        occ.position = True
        occ.velocity = False
        occ.acceleration = False
        occ.attitude = False
        occ.body_rate = False

        with self._target_lock:
            targets = [target.copy() for target in self._targets]

        for i in range(NUM_DRONES):
            self._occ_pubs[i].publish(occ)

            traj = TrajectorySetpoint()
            traj.position = [
                float(targets[i][0]),
                float(targets[i][1]),
                float(targets[i][2]),
            ]
            traj.yaw = 0.0
            self._traj_pubs[i].publish(traj)

    # ----------------------------------------------------------------------
    # Command helpers
    # ----------------------------------------------------------------------

    def _send_cmd(
        self,
        drone_idx: int,
        command: int,
        param1: float = 0.0,
        param2: float = 0.0,
    ):
        msg = VehicleCommand()
        msg.command = command
        msg.param1 = param1
        msg.param2 = param2
        msg.target_system = drone_idx + 1
        msg.target_component = 1
        msg.source_system = 1
        msg.source_component = 1
        msg.from_external = True
        self._cmd_pubs[drone_idx].publish(msg)

    def _set_offboard_mode(self, drone_idx: int):
        self._send_cmd(
            drone_idx,
            VehicleCommand.VEHICLE_CMD_DO_SET_MODE,
            1.0,
            6.0,
        )

    def _arm(self, drone_idx: int):
        self._send_cmd(
            drone_idx,
            VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM,
            1.0,
        )

    def _land(self, drone_idx: int):
        self._send_cmd(
            drone_idx,
            VehicleCommand.VEHICLE_CMD_NAV_LAND,
            0.0,
            0.0,
        )

    # ----------------------------------------------------------------------
    # Target helpers
    # ----------------------------------------------------------------------

    def _set_all_targets(self, positions: list[np.ndarray]):
        with self._target_lock:
            for i, pos in enumerate(positions):
                self._targets[i] = pos.copy()

    # ----------------------------------------------------------------------
    # Position helpers
    # ----------------------------------------------------------------------

    def _wait_for_positions(self, timeout: float = POSITION_WAIT_TIMEOUT_S) -> bool:
        self.get_logger().info('Waiting for all drone local positions...')
        start = time.time()

        while time.time() - start < timeout:
            if all(pos is not None for pos in self._local_pos):
                self.get_logger().info('All drone positions received.')
                return True
            time.sleep(0.2)

        self.get_logger().warn('Timeout waiting for local positions.')
        return False

    def _get_pos(self, drone_idx: int) -> np.ndarray:
        pos = self._local_pos[drone_idx]
        return np.array([pos.x, pos.y, pos.z], dtype=float)

    def _wait_all_arrival(
        self,
        targets: list[np.ndarray],
        tol: float = ARRIVAL_TOL_M,
        timeout: float = ARRIVAL_TIMEOUT_S,
    ) -> bool:
        start = time.time()

        while time.time() - start < timeout:
            arrived = True
            for i in range(NUM_DRONES):
                if self._local_pos[i] is None:
                    arrived = False
                    break

                dist = float(np.linalg.norm(self._get_pos(i) - targets[i]))
                if dist > tol:
                    arrived = False
                    break

            if arrived:
                return True

            time.sleep(0.1)

        self.get_logger().warn('Not all drones arrived within timeout.')
        return False

    def _compute_swarm_center(self) -> np.ndarray:
        positions = [self._get_pos(i) for i in range(NUM_DRONES)]
        return np.mean(positions, axis=0)

    def _compute_offsets(self, center: np.ndarray) -> list[np.ndarray]:
        return [self._get_pos(i) - center for i in range(NUM_DRONES)]

    def _arrowhead_targets(self, leader_pos: np.ndarray) -> list[np.ndarray]:
        """
        Arrowhead formation:
          Drone 1: leader/front-center
          Drone 2: rear-right
          Drone 3: rear-left
        """
        s = FORMATION_SPACING_M
        z = leader_pos[2]

        return [
            np.array([leader_pos[0],     leader_pos[1],     z], dtype=float),
            np.array([leader_pos[0] - s, leader_pos[1] + s, z], dtype=float),
            np.array([leader_pos[0] - s, leader_pos[1] - s, z], dtype=float),
        ]

    # ----------------------------------------------------------------------
    # Maneuver logic
    # ----------------------------------------------------------------------

    def _perform_pitch_roll(
        self,
        pitch_deg: float,
        roll_deg: float,
        hold_s: float = HOLD_DURATION_S,
    ):
        self.get_logger().info(
            f'=== PITCH/ROLL START: pitch={pitch_deg} deg, roll={roll_deg} deg ==='
        )

        center = self._compute_swarm_center()
        offsets = self._compute_offsets(center)

        tilted_positions = apply_pitch_roll(
            center=center,
            offsets=offsets,
            pitch_deg=pitch_deg,
            roll_deg=roll_deg,
        )

        self._set_all_targets(tilted_positions)
        self.get_logger().info('Setpoints sent. Waiting for tilted position...')

        self._wait_all_arrival(tilted_positions, tol=0.5, timeout=ARRIVAL_TIMEOUT_S)

        self.get_logger().info(f'Holding tilted position for {hold_s:.1f} s...')
        time.sleep(hold_s)

        restored_positions = [center + offset for offset in offsets]
        self._set_all_targets(restored_positions)
        self.get_logger().info('Restoring pre-maneuver positions...')

        self._wait_all_arrival(restored_positions, tol=0.5, timeout=ARRIVAL_TIMEOUT_S)

        self.get_logger().info('=== PITCH/ROLL COMPLETE ===')

    # ----------------------------------------------------------------------
    # Mission thread
    # ----------------------------------------------------------------------

    def _run_mission(self):
        self.get_logger().info('Mission thread started.')

        # Give heartbeat some time before switching mode
        self.get_logger().info('Establishing offboard heartbeat (2s)...')
        time.sleep(2.0)

        self.get_logger().info('Setting OFFBOARD mode for all drones...')
        for i in range(NUM_DRONES):
            self._set_offboard_mode(i)
        time.sleep(0.5)

        self.get_logger().info('Arming all drones...')
        for i in range(NUM_DRONES):
            self._arm(i)

        self.get_logger().info('Arm commands sent. Waiting for takeoff (15s)...')
        time.sleep(15.0)

        if not self._wait_for_positions():
            self.get_logger().error('Local positions were not received. Aborting mission.')
            return

        self.get_logger().info('Forming ARROWHEAD formation...')
        leader_pos = self._get_pos(0)
        arrowhead = self._arrowhead_targets(leader_pos)
        self._set_all_targets(arrowhead)
        self._wait_all_arrival(arrowhead, tol=0.5, timeout=ARRIVAL_TIMEOUT_S)

        self.get_logger().info(f'Stabilising formation ({STABILISE_PAUSE_S:.1f}s)...')
        time.sleep(STABILISE_PAUSE_S)

        self.get_logger().info(
            f'Executing PITCH maneuver: pitch={DEMO_PITCH_DEG} deg, roll=0 deg'
        )
        self._perform_pitch_roll(
            pitch_deg=DEMO_PITCH_DEG,
            roll_deg=0.0,
            hold_s=HOLD_DURATION_S,
        )

        self.get_logger().info(
            f'Stabilising between maneuvers ({STABILISE_PAUSE_S:.1f}s)...'
        )
        time.sleep(STABILISE_PAUSE_S)

        self.get_logger().info(
            f'Executing ROLL maneuver: pitch=0 deg, roll={DEMO_ROLL_DEG} deg'
        )
        self._perform_pitch_roll(
            pitch_deg=0.0,
            roll_deg=DEMO_ROLL_DEG,
            hold_s=HOLD_DURATION_S,
        )

        self.get_logger().info(
            f'Post-maneuver stabilisation ({STABILISE_PAUSE_S:.1f}s)...'
        )
        time.sleep(STABILISE_PAUSE_S)

        self.get_logger().info('Returning to level arrowhead formation...')
        leader_now = self._get_pos(0)
        level_arrowhead = self._arrowhead_targets(
            np.array([leader_now[0], leader_now[1], TAKEOFF_ALT_NED], dtype=float)
        )
        self._set_all_targets(level_arrowhead)
        self._wait_all_arrival(level_arrowhead, tol=0.5, timeout=ARRIVAL_TIMEOUT_S)

        self.get_logger().info(f'Holding level formation ({STABILISE_PAUSE_S:.1f}s)...')
        time.sleep(STABILISE_PAUSE_S)

        self.get_logger().info('Landing all drones...')
        for i in range(NUM_DRONES):
            self._land(i)

        self.get_logger().info('Land commands sent. Mission complete.')


def main(args=None):
    rclpy.init(args=args)
    node = PitchRollMissionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('Interrupted by user.')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
