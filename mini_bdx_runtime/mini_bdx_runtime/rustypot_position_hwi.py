import time

import numpy as np
import rustypot
from mini_bdx_runtime.duck_config import DuckConfig

HEAD_SERVO_IDS = frozenset({30, 31, 32, 33})


class DualBusFeetechIO:
    """Routes Feetech bus calls across legs (USB) and neck/head (UART) ports."""

    def __init__(
        self,
        leg_port: str = "/dev/ttyACM0",
        head_port: "str | None" = None,
        baudrate: int = 1000000,
    ):
        # head_port が None または leg_port と同じなら、単一バス（公式 v2 と同じ。14 台が 1 枚の基板）。
        # 首・頭だけ別基板（GPIO UART）の旧配線は、head_port="/dev/serial0" を渡す。
        self.leg_port = leg_port
        self.head_port = head_port
        self.io_legs = rustypot.feetech(leg_port, baudrate)
        if head_port and head_port != leg_port:
            self.io_head = rustypot.feetech(head_port, baudrate)
        else:
            self.io_head = self.io_legs

    def _split_ids(self, ids):
        leg_ids = [int(i) for i in ids if int(i) not in HEAD_SERVO_IDS]
        head_ids = [int(i) for i in ids if int(i) in HEAD_SERVO_IDS]
        return leg_ids, head_ids

    def _split_pairs(self, ids, values):
        leg_ids, leg_vals = [], []
        head_ids, head_vals = [], []
        for i, v in zip(ids, values):
            sid = int(i)
            val = float(v) if isinstance(v, (np.floating, float)) else int(v)
            if sid in HEAD_SERVO_IDS:
                head_ids.append(sid)
                head_vals.append(val)
            else:
                leg_ids.append(sid)
                leg_vals.append(val)
        return leg_ids, leg_vals, head_ids, head_vals

    def _call_ids(self, method_name: str, ids):
        leg_ids, head_ids = self._split_ids(ids)
        if leg_ids:
            getattr(self.io_legs, method_name)(leg_ids)
        if head_ids:
            getattr(self.io_head, method_name)(head_ids)

    def _call_pairs(self, method_name: str, ids, values):
        leg_ids, leg_vals, head_ids, head_vals = self._split_pairs(ids, values)
        if leg_ids:
            getattr(self.io_legs, method_name)(leg_ids, leg_vals)
        if head_ids:
            getattr(self.io_head, method_name)(head_ids, head_vals)

    def _read_ordered(self, method_name: str, ids):
        int_ids = [int(i) for i in ids]
        leg_ids, head_ids = self._split_ids(int_ids)
        results = {}
        if leg_ids:
            vals = getattr(self.io_legs, method_name)(leg_ids)
            for sid, val in zip(leg_ids, vals):
                results[sid] = val
        if head_ids:
            vals = getattr(self.io_head, method_name)(head_ids)
            for sid, val in zip(head_ids, vals):
                results[sid] = val
        return [results[sid] for sid in int_ids]

    def set_kps(self, ids, kps):
        self._call_pairs("set_kps", ids, kps)

    def set_kds(self, ids, kds):
        self._call_pairs("set_kds", ids, kds)

    def set_goal_time(self, ids, times):
        self._call_pairs("set_goal_time", ids, times)

    def set_mode(self, ids, modes):
        self._call_pairs("set_mode", ids, modes)

    def write_goal_position(self, ids, positions):
        self._call_pairs("write_goal_position", ids, positions)

    def enable_torque(self, ids):
        self._call_ids("enable_torque", ids)

    def disable_torque(self, ids):
        self._call_ids("disable_torque", ids)

    def read_present_position(self, ids):
        return self._read_ordered("read_present_position", ids)

    def read_present_velocity(self, ids):
        return self._read_ordered("read_present_velocity", ids)


class HWI:
    def __init__(
        self,
        duck_config: DuckConfig,
        usb_port: str = "/dev/ttyACM0",
        head_port: "str | None" = None,
    ):

        self.duck_config = duck_config

        # Order matters here (matches ONNX policy observation/action order).
        # Hardware IDs verified 2026-11-28: all 3 chains are reversed vs official.
        self.joints = {
            "left_hip_yaw": 24,
            "left_hip_roll": 23,
            "left_hip_pitch": 22,
            "left_knee": 21,
            "left_ankle": 20,
            "neck_pitch": 33,
            "head_pitch": 32,
            "head_yaw": 31,
            "head_roll": 30,
            # "left_antenna": None,
            # "right_antenna": None,
            "right_hip_yaw": 14,
            "right_hip_roll": 13,
            "right_hip_pitch": 12,
            "right_knee": 11,
            "right_ankle": 10,
        }

        self.zero_pos = {
            "left_hip_yaw": 0,
            "left_hip_roll": 0,
            "left_hip_pitch": 0,
            "left_knee": 0,
            "left_ankle": 0,
            "neck_pitch": 0,
            "head_pitch": 0,
            "head_yaw": 0,
            "head_roll": 0,
            # "left_antenna":0,
            # "right_antenna":0,
            "right_hip_yaw": 0,
            "right_hip_roll": 0,
            "right_hip_pitch": 0,
            "right_knee": 0,
            "right_ankle": 0,
        }

        self.init_pos = {
            "left_hip_yaw": 0.002,
            "left_hip_roll": 0.053,
            "left_hip_pitch": -0.63,
            "left_knee": 1.368,
            "left_ankle": -0.784,
            "neck_pitch": 0.0,
            "head_pitch": 0.0,
            "head_yaw": 0,
            "head_roll": 0,
            # "left_antenna": 0,
            # "right_antenna": 0,
            "right_hip_yaw": -0.003,
            "right_hip_roll": -0.065,
            "right_hip_pitch": 0.635,
            "right_knee": 1.379,
            "right_ankle": -0.796,
        }

        self.joints_offsets = self.duck_config.joints_offset
        # この実機は右脚の膝と足首だけ回転方向が公式と逆。股ピッチと左脚は公式のまま（2026-11-30 実機の保持試験 5 回の観察と、股の可動範囲の端（約±12°）の証拠に、64 通りの符号を当てはめて決定）
        self.joint_signs = {
            n: -1.0
            for n in ("right_knee", "right_ankle")
        }

        self.kps = np.ones(len(self.joints)) * 32  # default kp
        self.kds = np.ones(len(self.joints)) * 0  # default kd
        self.low_torque_kps = np.ones(len(self.joints)) * 2

        self.io = DualBusFeetechIO(usb_port, head_port, 1000000)

    def set_kps(self, kps):
        self.kps = kps
        self.io.set_kps(list(self.joints.values()), self.kps)

    def set_kds(self, kds):
        self.kds = kds
        self.io.set_kds(list(self.joints.values()), self.kds)

    def set_kp(self, id, kp):
        self.io.set_kps([id], [kp])

    def turn_on(self):
        self.io.set_kps(list(self.joints.values()), self.low_torque_kps)
        print("turn on : low KPS set")
        time.sleep(1)

        self.set_position_all(self.init_pos)
        print("turn on : init pos set")

        time.sleep(1)

        self.io.set_kps(list(self.joints.values()), self.kps)
        print("turn on : high kps")

    def turn_off(self):
        self.io.disable_torque(list(self.joints.values()))

    def set_position(self, joint_name, pos):
        """
        pos is in radians
        """
        id = self.joints[joint_name]
        pos = self.joint_signs.get(joint_name, 1.0) * pos + self.joints_offsets[joint_name]
        self.io.write_goal_position([id], [pos])

    def set_position_all(self, joints_positions):
        """
        joints_positions is a dictionary with joint names as keys and joint positions as values
        Warning: expects radians
        """
        ids_positions = {
            self.joints[joint]: self.joint_signs.get(joint, 1.0) * position + self.joints_offsets[joint]
            for joint, position in joints_positions.items()
        }

        self.io.write_goal_position(
            list(ids_positions.keys()), list(ids_positions.values())
        )

    def get_present_positions(self, ignore=[]):
        """
        Returns the present positions in radians
        """

        try:
            present_positions = self.io.read_present_position(
                list(self.joints.values())
            )
        except Exception as e:
            print(e)
            return None

        present_positions = [
            self.joint_signs.get(joint, 1.0) * (pos - self.joints_offsets[joint])
            for joint, pos in zip(self.joints.keys(), present_positions)
            if joint not in ignore
        ]
        return np.array(np.around(present_positions, 3))

    def get_present_velocities(self, rad_s=True, ignore=[]):
        """
        Returns the present velocities in rad/s (default) or rev/min
        """
        try:
            present_velocities = self.io.read_present_velocity(
                list(self.joints.values())
            )
        except Exception as e:
            print(e)
            return None

        present_velocities = [
            self.joint_signs.get(joint, 1.0) * vel
            for joint, vel in zip(self.joints.keys(), present_velocities)
            if joint not in ignore
        ]

        return np.array(np.around(present_velocities, 3))
