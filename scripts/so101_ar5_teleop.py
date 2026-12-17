"""SO101 主臂 → AR5 右臂实时遥操作桥接（50 Hz 关节空间跟随）。

- SO101 全程只读（COM3，1 Mbps，扭矩保持关闭）。
- AR5 使用 RtCommandServo/J 以 50 Hz 下发关节目标。
- 默认启动先按“SO101参考姿态 ↔ AR5规范化参考姿态”的已记录配对，平滑把 AR5
  预摆到与 SO101 当前姿态对应的位置；再以该位置为中立位开始相对跟随。
- 启动对齐后，以该对齐姿态为中立位；SO101 相对启动姿态的转角经增益映射成 AR5 各轴偏移。
- 当前默认映射：S1 shoulder_pan→AR5 J2，S3 elbow_flex→AR5 J4，S4 wrist_flex→AR5 J6，
  S5 wrist_roll→AR5 J7；均 gain=1.0、sign=+1。S2 shoulder_lift 和 S6 gripper 不映射。
  可加 --lock-joints 1 锁住指定 AR5 关节；J1 锁在启动角度，J3/J5 固定在参考角度。
- SO101 增量采用逐周期连续展开，越过±180°不会符号翻转；人为幅度上限已取消，
  只受 AR5 自身软限位(内缩0.5°)约束。限速60°/s，ServoJ Kp=0.05，网络容差80%。
- 跟随误差>15°持续0.5s、控制循环停顿>0.25s、串口或实时状态异常都会停机清理。
- --follow-posture 是旧的绝对角度比例镜像试验模式；正常使用默认启动对齐即可。
运行中按 Ctrl+C 会停伺服、回 NrtCommand、手动模式并下电。
"""
import argparse
import json
import math
import os
import statistics
import sys
import time
from datetime import datetime, timedelta
from pathlib import Path

# ---- Self-contained AR5 / SO101 IO (the only three entry scripts are kept) ----
SDK = Path(__file__).resolve().parents[1] / "vendor/xCoreSDK-Python-0.7.1/Release/windows"
RIGHT_IP = "192.168.1.160"
LOCAL_IP = "192.168.1.100"
MODEL = "AR5-5_0.7R-W4C4A2"
PLAN_PERIOD_S = 0.02
STATE_PERIOD_MS = 1


def read(method, *args):
    ec = {}
    value = method(*args, ec)
    if ec.get("ec") != 0:
        raise RuntimeError(f"{method.__name__}: {ec}")
    return value


def vector_double(arm, sdk, field, size):
    value = sdk.PyTypeVectorDouble()
    status = arm.getStateData(field, value, size)
    if status != 0:
        raise RuntimeError(f"getStateData({field}) 返回 {status}")
    return list(value.content())


call = read

VENDOR = Path(__file__).resolve().parents[1] / "vendor/so101-readonly-python"
if str(VENDOR) not in sys.path:
    sys.path.insert(0, str(VENDOR))
from scservo_sdk import (  # noqa: E402
    PortHandler, PacketHandler, GroupSyncRead, COMM_SUCCESS,
)

DEFAULT_PORT = "COM3"
DEFAULT_BAUD = 1_000_000
MODEL_NUMBER = 777
MAX_RES = 4095
ADDR_MIN_LIMIT = 9
ADDR_MAX_LIMIT = 11
ADDR_HOMING_OFFSET = 31
ADDR_TORQUE_ENABLE = 40
ADDR_PRESENT_POSITION = 56
ADDR_PRESENT_VOLTAGE = 62
ADDR_PRESENT_TEMPERATURE = 63
MOTOR_SPECS = (
    ("shoulder_pan", 1), ("shoulder_lift", 2), ("elbow_flex", 3),
    ("wrist_flex", 4), ("wrist_roll", 5), ("gripper", 6),
)
BODY_MOTORS = ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll")


class SO101Error(RuntimeError):
    pass


def decode_sign_magnitude(value, sign_bit):
    sign_mask = 1 << sign_bit
    magnitude = value & (sign_mask - 1)
    return -magnitude if value & sign_mask else magnitude


class SO101Leader:
    """六舵机 SO101 主臂的只读接口（从不写舵机寄存器）。"""

    def __init__(self, port=DEFAULT_PORT, baudrate=DEFAULT_BAUD):
        self.port = port
        self.baudrate = baudrate
        self.port_handler = None
        self.packet_handler = None
        self.sync_reader = None
        self.calibration = {}
        self.torque_enable = {}
        self.voltage = {}
        self.temperature = {}

    def _check(self, result, what):
        if result != COMM_SUCCESS:
            raise SO101Error(f"{what} 通信失败: {result}")

    def connect(self):
        port = PortHandler(self.port)
        port.baudrate = self.baudrate
        if not port.openPort():
            raise SO101Error(f"无法打开串口 {self.port}")
        self.port_handler = port
        self.packet_handler = PacketHandler(0)
        try:
            for name, sid in MOTOR_SPECS:
                model, comm, _err = self.packet_handler.ping(port, sid)
                self._check(comm, f"ping id={sid}")
                if model != MODEL_NUMBER:
                    raise SO101Error(f"id={sid} 型号为 {model}，期望 {MODEL_NUMBER}")
            self._read_state()
            self._read_calibration()
            reader = GroupSyncRead(port, self.packet_handler, ADDR_PRESENT_POSITION, 2)
            for _name, sid in MOTOR_SPECS:
                reader.addParam(sid)
            self.sync_reader = reader
        except BaseException:
            self.close()
            raise

    def _read_state(self):
        for name, sid in MOTOR_SPECS:
            torque, comm, _err = self.packet_handler.read1ByteTxRx(
                self.port_handler, sid, ADDR_TORQUE_ENABLE)
            self._check(comm, f"读取 {name} Torque_Enable")
            voltage, comm, _err = self.packet_handler.read1ByteTxRx(
                self.port_handler, sid, ADDR_PRESENT_VOLTAGE)
            self._check(comm, f"读取 {name} 电压")
            temperature, comm, _err = self.packet_handler.read1ByteTxRx(
                self.port_handler, sid, ADDR_PRESENT_TEMPERATURE)
            self._check(comm, f"读取 {name} 温度")
            self.torque_enable[name] = int(torque)
            self.voltage[name] = round(voltage * 0.1, 1)
            self.temperature[name] = int(temperature)

    def _read_calibration(self):
        for name, sid in MOTOR_SPECS:
            values = {}
            for key, addr in (("range_min", ADDR_MIN_LIMIT), ("range_max", ADDR_MAX_LIMIT),
                              ("homing_offset_raw", ADDR_HOMING_OFFSET)):
                value, comm, _err = self.packet_handler.read2ByteTxRx(
                    self.port_handler, sid, addr)
                self._check(comm, f"读取 {name} {key}")
                values[key] = int(value)
            values["homing_offset"] = decode_sign_magnitude(values["homing_offset_raw"], 11)
            values["id"] = sid
            values["drive_mode"] = 0
            self.calibration[name] = values

    def read_raw(self, retries=3):
        if self.sync_reader is None:
            raise SO101Error("SO101 未连接")
        last = None
        for _ in range(max(1, retries)):
            result = self.sync_reader.txRxPacket()
            if result == COMM_SUCCESS:
                out = {}
                for name, sid in MOTOR_SPECS:
                    value = self.sync_reader.getData(sid, ADDR_PRESENT_POSITION, 2)
                    out[name] = decode_sign_magnitude(int(value), 15)
                return out
            last = result
        raise SO101Error(f"SO101 SyncRead 失败: {last}")

    def calibrate_values(self, raw):
        out = {}
        for name in BODY_MOTORS:
            cal = self.calibration[name]
            mid = (cal["range_min"] + cal["range_max"]) / 2.0
            out[name] = (raw[name] - mid) * 360.0 / MAX_RES
        cal = self.calibration["gripper"]
        span = cal["range_max"] - cal["range_min"]
        if span <= 0:
            raise SO101Error("夹爪校准范围无效")
        value = (raw["gripper"] - cal["range_min"]) * 100.0 / span
        out["gripper"] = max(0.0, min(100.0, value))
        return out

    def in_recorded_range(self, raw):
        return {
            name: self.calibration[name]["range_min"] <= raw[name] <= self.calibration[name]["range_max"]
            for name, _sid in MOTOR_SPECS
        }

    def read(self, retries=3):
        raw = self.read_raw(retries=retries)
        return raw, self.calibrate_values(raw)

    def close(self):
        if self.port_handler is not None:
            try:
                self.port_handler.closePort()
            except Exception:
                pass
        self.port_handler = None
        self.sync_reader = None
        self.packet_handler = None

    def __enter__(self):
        self.connect()
        return self

    def __exit__(self, exc_type, exc, tb):
        self.close()
        return False


EVIDENCE = Path(__file__).resolve().parents[1] / "evidence"
SOFT_MARGIN_DEG = 0.5
MAX_JOINT_SPEED_DEG_S = 60.0
TRACKING_ERROR_LIMIT_DEG = 15.0
TRACKING_ERROR_CYCLES = 25
RT_NETWORK_TOLERANCE_PERCENT = 80
# 位置反馈补偿：Kp=1.0 实测会扰动并触发 kCollision；0.05 在静止保持3秒稳定、
# 能消除Kp=0时该姿态下 J2 约1.37° 的静态漂移。默认仅小幅启用，可--servoj-kp覆盖。
SERVOJ_KP = 0.05

# 首版映射：一轴 SO101 对应一个 AR5 关节，其余 AR5 关节保持启动角度。
# 关节对应关系固定；gain=1.0 让 AR5 相对转角与 SO101 相对转角一一对应。
# max_offset_deg=None：不再人为压小每轴幅度，只受 AR5 自身软限位(内缩0.5°)约束。
DEFAULT_MAPPING = (
    # S1 shoulder_pan 改映射到 AR5 J2；原先 S2 shoulder_lift→J2 取消，S2 当前未映射。
    dict(leader="shoulder_pan", ar5_joint=2, sign=1, gain=1.0, max_offset_deg=None),
    dict(leader="elbow_flex", ar5_joint=4, sign=1, gain=1.0, max_offset_deg=None),
    dict(leader="wrist_flex", ar5_joint=6, sign=1, gain=1.0, max_offset_deg=None),
    dict(leader="wrist_roll", ar5_joint=7, sign=1, gain=1.0, max_offset_deg=None),
)

# 启动对齐参考对：AR5 已确认的规范化姿态，对应 SO101 同一时刻的标定绝对角度。
# 来源：21:12:11 的实际遥操作启动记录（AR5=[177,-84,84,144,-9,59,-7]，
# SO101 标定读数如下）。SO101 的 zero 是校准范围中点，并非与 AR5 角度可直接相等。
AR5_ALIGNMENT_REF_DEG = (177.0, -84.0, 84.0, 144.0, -9.0, 59.0, -7.0)
SO101_ALIGNMENT_REF_DEG = {
    "shoulder_pan": 18.021978021978022,
    "shoulder_lift": -89.8021978021978,
    "elbow_flex": 119.95604395604396,
    "wrist_flex": 97.18681318681318,
    "wrist_roll": 35.64835164835165,
    "gripper": 49.550794747753976,
}


def wrapped_tick_delta(raw_tick, zero_tick):
    """支持多圈 wrist_roll 的 0..4095 周期折叠，返回有符号码值差。"""
    return ((raw_tick - zero_tick + 2048) % 4096) - 2048


def leader_delta_deg(raw_tick, zero_tick):
    return wrapped_tick_delta(raw_tick, zero_tick) * 360.0 / 4095.0


def desired_offsets_deg(leader_raw, zero_raw, mapping):
    offsets = [0.0] * 7
    leader_degs = {}
    for item in mapping:
        name = item["leader"]
        delta = leader_delta_deg(leader_raw[name], zero_raw[name])
        leader_degs[name] = delta
        offsets[item["ar5_joint"] - 1] += item["sign"] * item["gain"] * delta
    return offsets, leader_degs


def alignment_target_deg(leader_abs_deg, mapping):
    """由 SO101 当前绝对姿态计算对应 AR5 目标：参考AR5 + gain*(当前SO101-参考SO101)。"""
    target = list(AR5_ALIGNMENT_REF_DEG)
    for item in mapping:
        target[item["ar5_joint"] - 1] += (
            item["sign"] * item["gain"]
            * (leader_abs_deg[item["leader"]] - SO101_ALIGNMENT_REF_DEG[item["leader"]]))
    return target


class LeaderAngleTracker:
    """把 0..4095 的舵机码值相对启动零点做连续累计，避免 ±180° 处符号翻转。

    直接对 (raw-zero) 取模只能得到主值，越过 ±180° 时会从 -179° 突然跳到 +179°；
    servoJ 会把这种跳变当真目标，造成 AR5 在软限位两端来回扫。这里逐周期累加
    相邻码值的最短差，允许结果超过 ±180°；AR5 自身再按真实软限位截断。
    """

    def __init__(self, zero_raw, names):
        self.last_raw = {name: int(zero_raw[name]) for name in names}
        self.unwrapped_ticks = {name: 0 for name in names}

    def update(self, raw):
        deltas_deg = {}
        for name in self.last_raw:
            step = wrapped_tick_delta(int(raw[name]), self.last_raw[name])
            self.unwrapped_ticks[name] += step
            self.last_raw[name] = int(raw[name])
            deltas_deg[name] = self.unwrapped_ticks[name] * 360.0 / 4095.0
        return deltas_deg


def offsets_from_leader_deltas(leader_delta_deg, mapping):
    offsets = [0.0] * 7
    for item in mapping:
        offsets[item["ar5_joint"] - 1] += (
            item["sign"] * item["gain"] * leader_delta_deg[item["leader"]])
    return offsets


def clip(value, lo, hi):
    return max(lo, min(hi, value))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seconds", type=float, default=0.0,
                        help="运行秒数，默认 0 = 运行到 Ctrl+C")
    parser.add_argument("--port", default=DEFAULT_PORT)
    parser.add_argument("--baud", type=int, default=DEFAULT_BAUD)
    parser.add_argument("--only-leader", action="append", choices=BODY_MOTORS,
                        help="只启用指定 SO101 轴的映射，可重复；缺省启用全部")
    parser.add_argument("--lock-joints", nargs="+", type=int, choices=range(1, 8), metavar="J#",
                        help="把这些 AR5 关节锁定在启动角度，例如 --lock-joints 1 锁住 J1")
    parser.add_argument("--follow-posture", action="store_true",
                        help="姿态镜像模式：启动时按 SO101 当前绝对姿态预摆 AR5，之后持续按绝对姿态×比例跟随")
    parser.add_argument("--posture-scale", type=float, default=0.6,
                        help="--follow-posture 时 SO101 角度到 AR5 角度的整体比例，默认 0.6")
    parser.add_argument("--prealign-seconds", type=float, default=5.0,
                        help="AR5 平滑预摆到相似姿态的时间，默认 5 秒")
    parser.add_argument("--no-align-on-start", dest="align_on_start", action="store_false",
                        help="关闭启动时按SO101当前姿态自动预摆到对应AR5参考姿态（默认开启）")
    parser.set_defaults(align_on_start=True)
    parser.add_argument("--rt-network-tolerance", type=int, default=RT_NETWORK_TOLERANCE_PERCENT,
                        help="实时指令网络容差百分比(0-100)，默认80；须在进入RtCommand前设置")
    parser.add_argument("--servoj-kp", type=float, default=SERVOJ_KP,
                        help="ServoJ 位置反馈补偿增益；默认0.05，实测Kp=1.0会触发碰撞，勿随意调大")
    args = parser.parse_args()
    if not 0 <= args.rt_network_tolerance <= 100:
        raise ValueError("--rt-network-tolerance 必须在 0..100")
    if args.servoj_kp < 0:
        raise ValueError("--servoj-kp 不能为负")
    locked_joints = sorted(set(args.lock_joints or []))
    mapping = list(DEFAULT_MAPPING)
    if args.only_leader:
        mapping = [item for item in mapping if item["leader"] in args.only_leader]
        if not mapping:
            raise ValueError("--only-leader 没有匹配到映射项")
    # 被锁 AR5 关节不再接受任何 SO101 轴的目标变化。
    mapping = [item for item in mapping if item["ar5_joint"] not in locked_joints]
    if not mapping:
        raise ValueError("所有映射关节都被锁住，没有可遥操作的轴")
    map_joints = [item["ar5_joint"] for item in mapping]
    if len(set(map_joints)) != len(map_joints):
        raise ValueError("映射中 AR5 关节重复")

    stamp = datetime.now().astimezone()
    record = dict(time=stamp.isoformat(), mode="so101_to_ar5_teleop",
                  so101_port=args.port, ar5_ip=RIGHT_IP, ar5_local_ip=LOCAL_IP,
                  plan_period_s=PLAN_PERIOD_S, max_joint_speed_deg_s=MAX_JOINT_SPEED_DEG_S,
                  tracking_error_limit_deg=TRACKING_ERROR_LIMIT_DEG,
                  tracking_error_cycles=TRACKING_ERROR_CYCLES, servoj_kp=args.servoj_kp,
                  rt_network_tolerance_percent=args.rt_network_tolerance,
                  follow_posture=args.follow_posture, posture_scale=args.posture_scale,
                  align_on_start=args.align_on_start if not args.follow_posture else False,
                  leader_delta_unwrapping="continuous_time_unwrap",
                  explicitly_locked_joints=locked_joints,
                  mapping=mapping,
                  fixed_ar5_joints=[j for j in range(1, 8) if j not in map_joints],
                  samples=[])
    EVIDENCE.mkdir(exist_ok=True)
    output = EVIDENCE / stamp.strftime("SO101_AR5_teleop_%Y%m%d_%H%M%S_%f.json")

    leader = SO101Leader(port=args.port, baudrate=args.baud)
    arm = None
    rt = None
    sdk = None
    so101_connected = receive_started = servo_started = move_started = False
    primary = None
    cleanup_errors = []
    stopped_by_user = False
    try:
        # 1) 先只读连接 SO101，并确认六个舵机都没有使能扭矩。
        leader.connect()
        so101_connected = True
        record["so101_model_number"] = 777
        record["so101_torque_enable"] = dict(leader.torque_enable)
        record["so101_voltage"] = dict(leader.voltage)
        record["so101_temperature_c"] = dict(leader.temperature)
        if any(leader.torque_enable.values()):
            raise RuntimeError("SO101 并非全部扭矩关闭；主臂应保持可手掰")

        # 2) 读取主臂零位原始码值。
        zero_raw = leader.read_raw()
        leader_tracker = LeaderAngleTracker(
            zero_raw, [item["leader"] for item in mapping])
        record["so101_zero_raw"] = zero_raw
        leader_abs_deg = leader.calibrate_values(zero_raw)
        record["so101_zero_abs_deg"] = leader_abs_deg
        print("SO101 已连接（只读，扭矩全关）。中立位原始码值:",
              [zero_raw[name] for name in BODY_MOTORS], flush=True)
        print("SO101 当前标定角度:", {k: round(v, 2) for k, v in leader_abs_deg.items()}, flush=True)
        print("映射（SO101 → AR5，gain，±限幅）:")
        for item in mapping:
            limit_txt = ("仅AR5软限位" if item["max_offset_deg"] is None
                         else f"±{item['max_offset_deg']:g}°")
            print(f"  {item['leader']:<13} → J{item['ar5_joint']:<2} gain={item['gain']} "
                  f"{limit_txt} sign={item['sign']:+d}", flush=True)
        print("固定不动的 AR5 关节:", record["fixed_ar5_joints"], flush=True)

        # 3) 连接 AR5，检查基础状态，进入官方示例的实时顺序。
        sys.path.insert(0, str(SDK))
        with os.add_dll_directory(str(SDK)):
            import xCoreSDK_python as sdk_module
            sdk = sdk_module
            arm = sdk.xMateErProRobot()
            arm.connectToRobot(RIGHT_IP, LOCAL_IP)
            info = call(arm.robotInfo)
            record.update(ar5_model=info.type, ar5_controller=info.version, ar5_sdk=arm.sdkVersion())
            if info.type != MODEL or info.joint_num != 7:
                raise RuntimeError(f"AR5 设备不符：{info.type} / {info.joint_num}")
            mode, state, power = call(arm.operateMode), call(arm.operationState), call(arm.powerState)
            record.update(mode_before=str(mode), state_before=str(state), power_before=str(power))
            print("AR5 初始:", info.type, info.version, mode, state, power, flush=True)
            if mode != sdk.OperateMode.manual or state != sdk.OperationState.idle:
                raise RuntimeError("AR5 起始必须为手动且空闲")
            if power not in (sdk.PowerState.off, sdk.PowerState.on):
                raise RuntimeError(f"AR5 安全状态异常：{power}")
            raw_limits = sdk.PyTypeVectorArrayDouble2()
            if not call(arm.getSoftLimit, raw_limits):
                raise RuntimeError("AR5 软限位未启用")
            limits = raw_limits.content()
            if len(limits) < 7:
                raise RuntimeError("AR5 软限位数据不完整")
            soft_deg = [[math.degrees(limits[i][0]), math.degrees(limits[i][1])] for i in range(7)]
            record["ar5_soft_limits_deg"] = soft_deg
            ec = {}
            arm.setRtNetworkTolerance(args.rt_network_tolerance, ec)
            record["setRtNetworkTolerance"] = dict(ec)
            print(f"实时网络容差 setRtNetworkTolerance({args.rt_network_tolerance}):", ec, flush=True)
            if ec.get("ec") != 0:
                raise RuntimeError(f"设置实时网络容差失败：{ec}")
            ec = {}
            arm.setOperateMode(sdk.OperateMode.automatic, ec)
            record["setOperateMode_automatic"] = dict(ec)
            if ec.get("ec") != 0:
                raise RuntimeError(f"切自动失败：{ec}")
            ec = {}
            arm.setMotionControlMode(sdk.MotionControlMode.RtCommandMode, ec)
            record["setMotionControlMode_Rt"] = dict(ec)
            if ec.get("ec") != 0:
                raise RuntimeError(f"切 RtCommand 失败：{ec}")
            if call(arm.powerState) != sdk.PowerState.on:
                ec = {}
                arm.setPowerState(True, ec)
                record["setPowerState_on"] = dict(ec)
                if ec.get("ec") != 0:
                    raise RuntimeError(f"AR5 上电失败：{ec}")
                for _ in range(100):
                    if call(arm.powerState) == sdk.PowerState.on:
                        break
                    time.sleep(0.1)
                else:
                    raise RuntimeError("AR5 上电状态未确认")
            rt = arm.getRtMotionController()
            record["ar5_controller_type"] = type(rt).__name__
            arm.startReceiveRobotState(timedelta(milliseconds=STATE_PERIOD_MS),
                                       [sdk.RtSupportedFields.jointPos_m])
            receive_started = True
            while not arm.updateRobotState(timedelta(milliseconds=100)):
                pass
            while arm.updateRobotState(timedelta(seconds=0)):
                pass
            q0 = vector_double(arm, sdk, sdk.RtSupportedFields.jointPos_m, 7)
            q0_deg = [math.degrees(v) for v in q0]
            record["ar5_q0_deg"] = q0_deg
            print("AR5 起始七轴（°）:", [round(v, 4) for v in q0_deg], flush=True)

            # 姿态镜像模式：SO101 的绝对标定角度按 posture_scale 缩放，经相同的
            # 关节映射得到 AR5 的弯曲初始姿态，之后每个周期都按绝对角度更新。
            # 两机结构/零位不同，不保证同一套角度对应完全相同的物理构型。
            center_deg = list(q0_deg)
            ready_offsets = [0.0] * 7
            if args.follow_posture:
                if not 0.05 <= args.posture_scale <= 1.0:
                    raise ValueError("--posture-scale 建议在 0.05~1.0 之间")
                for item in mapping:
                    i = item["ar5_joint"] - 1
                    ready_offsets[i] += args.posture_scale * item["sign"] * leader_abs_deg[item["leader"]]
                for i in range(7):
                    lo_limit = soft_deg[i][0] + SOFT_MARGIN_DEG
                    hi_limit = soft_deg[i][1] - SOFT_MARGIN_DEG
                    # 绝对目标：AR5 七轴零位是固定参考，不随当前 q0 叠加。
                    center_deg[i] = clip(ready_offsets[i], lo_limit, hi_limit)
                for j in locked_joints:
                    # 锁住的关节不参与绝对映射，主动保持在启动角度。
                    center_deg[j - 1] = q0_deg[j - 1]
                record["ready_offsets_deg"] = ready_offsets
                print("按 SO101 当前姿态计算的 AR5 预摆目标（°）:",
                      [round(v, 2) for v in center_deg], flush=True)
                print(f"姿态比例 {args.posture_scale:g}，预摆时间 {args.prealign_seconds:g}s；"
                      "随后按 SO101 绝对角度持续镜像。", flush=True)
            elif args.align_on_start:
                raw_target = alignment_target_deg(leader_abs_deg, mapping)
                # 显式锁定的 AR5 关节不动；其余轴（含未映射的J3/J5）回到参考姿态附近。
                for j in locked_joints:
                    raw_target[j - 1] = q0_deg[j - 1]
                aligned_target = []
                clip_delta = []
                for i in range(7):
                    lo_limit = soft_deg[i][0] + SOFT_MARGIN_DEG
                    hi_limit = soft_deg[i][1] - SOFT_MARGIN_DEG
                    clipped = clip(raw_target[i], lo_limit, hi_limit)
                    aligned_target.append(clipped)
                    clip_delta.append(clipped - raw_target[i])
                center_deg = aligned_target
                record.update(alignment_reference_ar5_deg=AR5_ALIGNMENT_REF_DEG,
                              alignment_reference_so101_deg=SO101_ALIGNMENT_REF_DEG,
                              alignment_raw_target_deg=raw_target,
                              alignment_clip_deg=clip_delta,
                              alignment_delta_from_start_deg=[
                                  aligned_target[i] - q0_deg[i] for i in range(7)])
                print("SO101 相对对齐参考的偏差（°）:", {
                    k: round(leader_abs_deg[k] - SO101_ALIGNMENT_REF_DEG[k], 3)
                    for k in leader_abs_deg if k in SO101_ALIGNMENT_REF_DEG and
                    any(item["leader"] == k for item in mapping)}, flush=True)
                print("启动对齐目标 AR5（°）:", [round(v, 3) for v in aligned_target], flush=True)
                print("从当前AR5到对齐目标的位移（°）:",
                      [round(aligned_target[i] - q0_deg[i], 3) for i in range(7)], flush=True)
                if any(abs(v) > 0.01 for v in clip_delta):
                    print("对齐目标触及软限位内缩范围，截断量（°）:",
                          [round(v, 3) for v in clip_delta], flush=True)
                print(f"将在 {args.prealign_seconds:g}s 内平滑预摆到对应姿态，"
                      "锁定关节保持启动角度。", flush=True)
            record["ar5_center_deg"] = center_deg

            # 每个 AR5 关节的安全目标包络：软限位内缩 + 相对中立姿态的最大偏移。
            safe_lo = [0.0] * 7
            safe_hi = [0.0] * 7
            max_offsets = [0.0] * 7
            for item in mapping:
                i = item["ar5_joint"] - 1
                max_offsets[i] = item["max_offset_deg"]
            for i in range(7):
                lo_limit = soft_deg[i][0] + SOFT_MARGIN_DEG
                hi_limit = soft_deg[i][1] - SOFT_MARGIN_DEG
                if args.follow_posture:
                    if i + 1 in locked_joints:
                        safe_lo[i] = q0_deg[i]
                        safe_hi[i] = q0_deg[i]
                    else:
                        # 绝对姿态模式允许在中立位两侧走完整软限位范围（仍内缩 0.5°）。
                        safe_lo[i] = lo_limit
                        safe_hi[i] = hi_limit
                else:
                    if max_offsets[i] is None:
                        # 取消人为幅值上限，只保留 AR5 软限位内缩后的完整范围。
                        safe_lo[i] = lo_limit
                        safe_hi[i] = hi_limit
                    else:
                        safe_lo[i] = max(lo_limit, center_deg[i] - max_offsets[i])
                        safe_hi[i] = min(hi_limit, center_deg[i] + max_offsets[i])
                if not safe_lo[i] <= center_deg[i] <= safe_hi[i]:
                    raise RuntimeError(f"J{i + 1} 中立位在安全包络外")
            record["ar5_safe_envelope_deg"] = [[safe_lo[i], safe_hi[i]] for i in range(7)]

            ec = {}
            rt.setServoJoint(PLAN_PERIOD_S, PLAN_PERIOD_S, args.servoj_kp, ec)
            record["setServoJoint"] = dict(ec)
            if ec.get("ec") != 0:
                raise RuntimeError(f"setServoJoint 失败：{ec}")
            print(f"ServoJ 参数: T={PLAN_PERIOD_S}s lookahead={PLAN_PERIOD_S}s Kp={args.servoj_kp}", flush=True)
            servo_started = True
            rt.startMove(sdk.RtControllerMode.jointPosition)
            move_started = True
            print("AR5 实时伺服已启动，开始 50 Hz 跟随。现在可以缓慢移动 SO101 主臂。", flush=True)

            started = time.perf_counter()
            last_loop = started
            next_tick = started
            last_target_deg = list(q0_deg)
            max_actual_delta = [0.0] * 7
            max_target_delta = [0.0] * 7
            max_track_err = [0.0] * 7
            tracking_bad_count = 0
            commands = 0
            send_ms = []
            loop_ms = []
            last_print = -1.0
            while True:
                loop_start = time.perf_counter()
                elapsed = loop_start - started
                if args.seconds > 0 and elapsed >= args.seconds:
                    break
                loop_gap = loop_start - last_loop
                if loop_gap > 0.25:
                    raise RuntimeError(
                        f"控制循环停顿 {loop_gap:.3f}s（实时每周期0.02s），为安全停止跟随")
                # 主臂读取失败会显式抛异常，外层立即停伺服并下电。
                raw = leader.read_raw()
                ldeg = leader_tracker.update(raw)
                desired_offsets = offsets_from_leader_deltas(ldeg, mapping)
                prealigning = ((args.follow_posture or args.align_on_start)
                               and args.prealign_seconds > 0
                               and elapsed < args.prealign_seconds)
                if prealigning:
                    # smoothstep 从当前 AR5 姿态缓慢对齐到中立位（启动对齐或姿态镜像）。
                    u = elapsed / args.prealign_seconds
                    blend = u * u * (3.0 - 2.0 * u)
                    desired_deg = [q0_deg[i] + (center_deg[i] - q0_deg[i]) * blend for i in range(7)]
                elif args.follow_posture:
                    leader_now_deg = leader.calibrate_values(raw)
                    abs_offsets = [0.0] * 7
                    for item in mapping:
                        abs_offsets[item["ar5_joint"] - 1] += (
                            args.posture_scale * item["sign"] * leader_now_deg[item["leader"]])
                    desired_deg = list(abs_offsets)
                    for j in locked_joints:
                        desired_deg[j - 1] = q0_deg[j - 1]
                    desired_deg = [clip(desired_deg[i], safe_lo[i], safe_hi[i]) for i in range(7)]
                else:
                    desired_deg = [center_deg[i] + desired_offsets[i] for i in range(7)]
                    desired_deg = [clip(desired_deg[i], safe_lo[i], safe_hi[i]) for i in range(7)]

                # 排空积压的 1ms 状态帧并取最新实际角度。
                drained = 0
                while arm.updateRobotState(timedelta(seconds=0)):
                    drained += 1
                    if drained > 5000:
                        raise RuntimeError("AR5 实时状态队列积压异常")
                if rt.hasMotionError():
                    raise RuntimeError("AR5 报告实时运动错误")
                measured = vector_double(arm, sdk, sdk.RtSupportedFields.jointPos_m, 7)
                measured_deg = [math.degrees(v) for v in measured]

                # 限速轨迹：每周期目标变化不超过 MAX_JOINT_SPEED_DEG_S。
                dt = min(max(loop_start - last_loop, 0.001), 0.1)
                last_loop = loop_start
                max_step = MAX_JOINT_SPEED_DEG_S * dt
                target_deg = []
                for i in range(7):
                    change = clip(desired_deg[i] - last_target_deg[i], -max_step, max_step)
                    target_deg.append(last_target_deg[i] + change)
                last_target_deg = target_deg
                target_rad = [math.radians(v) for v in target_deg]
                command = sdk.JointPosition(target_rad)
                t_send = time.perf_counter()
                rt.sendCommand(command)
                send_ms.append((time.perf_counter() - t_send) * 1000.0)
                commands += 1
                loop_ms.append((time.perf_counter() - loop_start) * 1000.0)

                offsets_now = [target_deg[i] - q0_deg[i] for i in range(7)]
                actual_now = [measured_deg[i] - q0_deg[i] for i in range(7)]
                error_now = [target_deg[i] - measured_deg[i] for i in range(7)]
                for i in range(7):
                    max_actual_delta[i] = max(max_actual_delta[i], abs(actual_now[i]))
                    max_target_delta[i] = max(max_target_delta[i], abs(offsets_now[i]))
                    max_track_err[i] = max(max_track_err[i], abs(error_now[i]))
                if max(abs(v) for v in error_now) > TRACKING_ERROR_LIMIT_DEG:
                    tracking_bad_count += 1
                else:
                    tracking_bad_count = 0
                if tracking_bad_count >= TRACKING_ERROR_CYCLES:
                    raise RuntimeError(f"AR5 跟随误差超过 {TRACKING_ERROR_LIMIT_DEG}° 持续 "
                                       f"{tracking_bad_count} 周期")
                # 每 0.25s 打一行状态；采样按控制周期全部保留在 JSON（通常运行时间短）。
                if elapsed - last_print >= 0.25:
                    last_print = elapsed
                    leader_txt = " ".join(f"{k[:5]}={v:+.1f}°" for k, v in ldeg.items())
                    arm_txt = " ".join(f"J{i + 1}={offsets_now[i]:+.2f}°" for i in range(7)
                                       if abs(offsets_now[i]) > 0.005 or (i + 1) in map_joints)
                    mode_txt = "预摆对齐" if prealigning else "随动"
                    print(f"t={elapsed:5.2f}s [{mode_txt}] 主臂Δ[{leader_txt}] → AR5目标[{arm_txt}] "
                          f"实际最大跟随误差 {max(abs(v) for v in error_now):.3f}°", flush=True)
                samples = record["samples"]
                if len(samples) < 30000:
                    samples.append(dict(t=round(elapsed, 4), leader_raw=raw,
                                        leader_delta_deg={k: round(v, 3) for k, v in ldeg.items()},
                                        target_offset_deg=[round(v, 4) for v in offsets_now],
                                        actual_offset_deg=[round(v, 4) for v in actual_now],
                                        tracking_error_deg=[round(v, 4) for v in error_now]))
                next_tick += PLAN_PERIOD_S
                wait = next_tick - time.perf_counter()
                if wait > 0:
                    time.sleep(wait)
                else:
                    next_tick = time.perf_counter()
            record.update(commands_sent=commands, elapsed_s=time.perf_counter() - started,
                          loop_ms=dict(median=statistics.median(loop_ms), max=max(loop_ms)),
                          send_ms=dict(median=statistics.median(send_ms), max=max(send_ms)),
                          max_target_offset_deg=max_target_delta,
                          max_actual_offset_deg=max_actual_delta,
                          max_abs_tracking_error_deg=max_track_err,
                          so101_end_raw=raw)
            print(f"实时跟随结束：{commands} 周期，实际 "
                  f"{commands / record['elapsed_s']:.1f} Hz；各轴最大目标偏移 "
                  f"{[round(v, 3) for v in max_target_delta]}°，实际最大偏移 "
                  f"{[round(v, 3) for v in max_actual_delta]}°", flush=True)
            print("各轴最大跟踪误差（°）:", [round(v, 4) for v in max_track_err], flush=True)
    except KeyboardInterrupt:
        stopped_by_user = True
        record["stopped_by_user"] = True
        print("\n收到 Ctrl+C，停止遥操作并下电。", flush=True)
    except BaseException as exc:
        primary = exc
        record["error"] = repr(exc)
        print("异常:", type(exc).__name__, repr(exc), flush=True)
    finally:
        if rt is not None:
            if servo_started:
                try:
                    rt.stopServoJoint()
                    record["stopServoJoint"] = True
                except BaseException as exc:
                    cleanup_errors.append(f"stopServoJoint: {exc!r}")
            if move_started:
                try:
                    rt.stopMove()
                    record["stopMove"] = True
                except BaseException as exc:
                    cleanup_errors.append(f"stopMove: {exc!r}")
        if receive_started and arm is not None:
            try:
                arm.stopReceiveRobotState()
                record["stopReceiveRobotState"] = True
                time.sleep(0.08)
            except BaseException as exc:
                cleanup_errors.append(f"stopReceiveRobotState: {exc!r}")
        if arm is not None and sdk is not None:
            # 实时运动错误(碰撞/跟随误差等)后控制器可能短暂拒绝模式切换；
            # 顺序重试 NRT→手动→下电，避免只执行一次时残留自动上电状态。
            for attempt in range(8):
                try:
                    ec = {}
                    arm.setMotionControlMode(sdk.MotionControlMode.NrtCommandMode, ec)
                    record["restore_Nrt"] = dict(ec)
                    if ec.get("ec") == 0:
                        break
                except BaseException as exc:
                    record["restore_Nrt"] = {"exception": repr(exc)}
                time.sleep(0.2)
            time.sleep(0.15)
            for attempt in range(12):
                try:
                    ec = {}
                    arm.setOperateMode(sdk.OperateMode.manual, ec)
                    record["restore_manual"] = dict(ec)
                    if ec.get("ec") == 0:
                        break
                except BaseException as exc:
                    record["restore_manual"] = {"exception": repr(exc)}
                time.sleep(0.2)
            time.sleep(0.1)
            for attempt in range(8):
                try:
                    ec = {}
                    arm.setPowerState(False, ec)
                    record["power_off_after"] = dict(ec)
                    if ec.get("ec") == 0:
                        break
                except BaseException as exc:
                    record["power_off_after"] = {"exception": repr(exc)}
                time.sleep(0.2)
            try:
                record["mode_after"] = str(call(arm.operateMode))
                record["state_after"] = str(call(arm.operationState))
                record["power_after"] = str(call(arm.powerState))
                record["joints_after_deg"] = [math.degrees(v) for v in call(arm.jointPos)[:7]]
                print("after:", record["mode_after"], record["state_after"], record["power_after"],
                      [round(v, 4) for v in record["joints_after_deg"]], flush=True)
                if record["mode_after"] != "OperateMode.manual":
                    cleanup_errors.append("after: 未恢复到手动模式")
                if record["power_after"] != "PowerState.off":
                    cleanup_errors.append("after: 未确认下电")
            except BaseException as exc:
                cleanup_errors.append(f"read after: {exc!r}")
            if "commands" in locals():
                record.update(commands_sent=commands,
                              elapsed_s=time.perf_counter() - started,
                              max_target_offset_deg=max_target_delta,
                              max_actual_offset_deg=max_actual_delta,
                              max_abs_tracking_error_deg=max_track_err,
                              partial_session=True)
            try:
                ec = {}
                arm.disconnectFromRobot(ec)
                record["disconnect"] = dict(ec)
            except BaseException as exc:
                cleanup_errors.append(f"disconnect: {exc!r}")
        if so101_connected:
            try:
                leader.close()
                record["so101_closed"] = True
            except BaseException as exc:
                cleanup_errors.append(f"so101 close: {exc!r}")
        if cleanup_errors:
            record["cleanup_errors"] = cleanup_errors
            primary = primary or RuntimeError("cleanup: " + "; ".join(cleanup_errors))
            for message in cleanup_errors:
                print("清理问题:", message, file=sys.stderr)
        record["success"] = primary is None
        if primary is not None:
            record["error"] = repr(primary)
        with output.open("x", encoding="utf-8") as f:
            json.dump(record, f, ensure_ascii=False, indent=2, allow_nan=False)
        print("记录:", output, flush=True)
    if primary is not None:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
