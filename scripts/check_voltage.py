from pypot.feetech import FeetechSTS3215IO

io_legs = FeetechSTS3215IO("/dev/ttyACM0", baudrate=1000000, use_sync_read=True)
# 既定は単一バス（首・頭も /dev/ttyACM0）。旧配線は OPENDUCK_HEAD_PORT=/dev/serial0 を指定する。
import os

HEAD_PORT = os.environ.get("OPENDUCK_HEAD_PORT", "/dev/ttyACM0")
io_head = (
    io_legs
    if HEAD_PORT == "/dev/ttyACM0"
    else FeetechSTS3215IO(HEAD_PORT, baudrate=1000000, use_sync_read=True)
)

joints = {
    "left_hip_yaw": 24,
    "left_hip_roll": 23,
    "left_hip_pitch": 22,
    "left_knee": 21,
    "left_ankle": 20,
    "neck_pitch": 33,
    "head_pitch": 32,
    "head_yaw": 31,
    "head_roll": 30,
    "right_hip_yaw": 14,
    "right_hip_roll": 13,
    "right_hip_pitch": 12,
    "right_knee": 11,
    "right_ankle": 10,
}

leg_ids = [sid for sid in joints.values() if sid < 30]
head_ids = [sid for sid in joints.values() if sid >= 30]

v_map = dict(zip(leg_ids, io_legs.get_present_voltage(leg_ids)))
v_map.update(dict(zip(head_ids, io_head.get_present_voltage(head_ids))))

for name, sid in joints.items():
    print(f"{name:16s} [ID {sid}]: {round(v_map[sid] * 0.1, 2):.1f} V")
