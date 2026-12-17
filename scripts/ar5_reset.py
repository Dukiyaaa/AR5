"""右臂回零复位：运行后直接通过 SDK 用 MoveAbsJ 回到七轴全零的初始打平姿态。

先做手动/空闲/软限位检查，结束后自动下电；无交互输入。
"""
import argparse
import json
import math
import os
import sys
import time
from datetime import datetime
from pathlib import Path

SDK = Path(__file__).resolve().parents[1] / "vendor/xCoreSDK-Python-0.7.1/Release/windows"
RIGHT_IP = "192.168.1.160"


def read(method, *args):
    ec = {}
    value = method(*args, ec)
    if ec.get("ec") != 0:
        raise RuntimeError(f"{method.__name__}: {ec}")
    return value


call = read


def positions(arm):
    values = [math.degrees(q) for q in call(arm.jointPos)[:7]]
    if len(values) != 7 or not all(map(math.isfinite, values)):
        raise RuntimeError("关节角读回无效")
    return values


def wait_for_power(arm, sdk, desired):
    actual = call(arm.powerState)
    while actual != desired:
        if actual not in (sdk.PowerState.off, sdk.PowerState.on):
            raise RuntimeError(f"上下电过程中出现异常状态：{actual}")
        time.sleep(0.1)
        actual = call(arm.powerState)
    return actual


EVIDENCE = Path(__file__).resolve().parents[1] / "evidence"
MODEL = "AR5-5_0.7R-W4C4A2"
HOME_DEG = [0.0] * 7
JOINT_SPEED = 1  # MoveAbsJ 关节速度比例 100%（SDK 允许 0–1，1 为参数上限）
HOME_TOL_DEG = 0.05  # 回零后每轴允许的最大偏差
SOFT_MARGIN_DEG = 0.05  # 当前位置和零位都须离软限位至少这么远
PROGRESS_EPS_DEG = 0.01  # 判定角度是否在变化的阈值
CONFIRM_DRIFT_DEG = 0.05  # 确认或上电期间允许的最大姿态漂移
POLL_INTERVAL_S = 0.05


def preflight(arm, sdk, record):
    """只读检查设备、状态和软限位；返回当前七轴角度（度）。"""
    info = call(arm.robotInfo)
    if info.type != MODEL or info.joint_num != 7:
        raise RuntimeError(f"设备不符：{info.type}，{info.joint_num} 轴")
    mode = call(arm.operateMode)
    state = call(arm.operationState)
    power = call(arm.powerState)
    record.update(mode=str(mode), state=str(state), power_initial=str(power),
                  model=info.type, controller=info.version, sdk=arm.sdkVersion(), axes=info.joint_num)
    if mode != sdk.OperateMode.manual:
        raise RuntimeError("复位仅在手动模式下允许")
    if state != sdk.OperationState.idle:
        raise RuntimeError(f"机器人不是空闲状态：{state}")
    if power not in (sdk.PowerState.off, sdk.PowerState.on):
        raise RuntimeError(f"电机或安全状态异常：{power}")
    raw = sdk.PyTypeVectorArrayDouble2()
    if not call(arm.getSoftLimit, raw):
        raise RuntimeError("控制器软限位未启用，取消复位")
    limits = raw.content()
    if len(limits) < 7:
        raise RuntimeError("未读到完整七轴软限位")
    limits_deg = []
    for i in range(7):
        if len(limits[i]) < 2:
            raise RuntimeError(f"J{i + 1} 软限位数据无效")
        lo, hi = map(math.degrees, limits[i][:2])
        if not (math.isfinite(lo) and math.isfinite(hi) and lo + SOFT_MARGIN_DEG < HOME_DEG[i] < hi - SOFT_MARGIN_DEG):
            raise RuntimeError(f"J{i + 1} 零位不在软限位安全范围内：[{lo:g}°, {hi:g}°]")
        limits_deg.append([lo, hi])
    current = positions(arm)
    for i, value in enumerate(current):
        lo, hi = limits_deg[i]
        if not lo + SOFT_MARGIN_DEG < value < hi - SOFT_MARGIN_DEG:
            raise RuntimeError(f"J{i + 1} 当前角度 {value:g}° 超出软限位安全范围")
    record["soft_limits_deg"] = limits_deg
    return current


def wait_until_home(arm, sdk, before, record):
    """持续等待 MoveAbsJ 执行完成；到达全零且 idle 才算成功，不设时间上限。"""
    saw_motion = False
    while True:
        power = call(arm.powerState)
        if power != sdk.PowerState.on:
            raise RuntimeError(f"复位过程中电机状态异常：{power}")
        state = call(arm.operationState)
        now = positions(arm)
        record["last_deg"] = now
        if max(abs(a - b) for a, b in zip(now, before)) > PROGRESS_EPS_DEG:
            saw_motion = True
        error = max(abs(v - h) for v, h in zip(now, HOME_DEG))
        record["max_home_error_deg"] = error
        if state == sdk.OperationState.idle:
            if error <= HOME_TOL_DEG:
                record.update(after_deg=now, motion_finished=True, max_home_error_deg=error)
                return
            record["after_deg"] = now
            if saw_motion:
                raise RuntimeError("机器人提前停止，未到达零位")
        elif state != sdk.OperationState.moving:
            raise RuntimeError(f"复位过程中出现异常状态：{state}")
        time.sleep(POLL_INTERVAL_S)


def reset(arm, sdk, record):
    """交互确认后回零；异常时停止、等待空闲并下电。"""
    before = preflight(arm, sdk, record)
    record["before_deg"] = before
    record["home_deg"] = list(HOME_DEG)
    record["home_tol_deg"] = HOME_TOL_DEG
    print("当前七轴角度（°）：" + ", ".join(f"J{i + 1}={v:.4f}" for i, v in enumerate(before)))
    print("复位目标（°）：" + ", ".join(f"J{i + 1}=0" for i in range(7)))
    if max(abs(v) for v in before) <= HOME_TOL_DEG:
        record["already_home"] = True
        print("右臂已经在零位，不需要运动，也不改变上下电状态。")
        return
    max_travel = max(abs(v - h) for v, h in zip(before, HOME_DEG))
    print(f"最大关节行程 {max_travel:.3f}°，关节速度比例 {JOINT_SPEED * 100:g}%。")
    print("开始复位。")

    # 正式发运动指令前再完整检查一次，防止连接/读取期间模式、状态或姿态变化。
    confirmed = preflight(arm, sdk, record)
    drift = max(abs(a - b) for a, b in zip(confirmed, before))
    record["confirm_drift_deg"] = drift
    if drift > CONFIRM_DRIFT_DEG:
        raise RuntimeError(f"确认期间姿态变化 {drift:.4f}°，取消复位")
    before = confirmed
    record["before_deg"] = before
    if max(abs(v) for v in before) <= HOME_TOL_DEG:
        record["already_home"] = True
        print("右臂已经在零位，不需要运动。")
        return

    primary = None
    try:
        if call(arm.powerState) != sdk.PowerState.on:
            print("SDK 正在请求上电……", flush=True)
            record["sdk_power_on_requested"] = True
            call(arm.setPowerState, True)
            wait_for_power(arm, sdk, sdk.PowerState.on)
            record["sdk_power_on_confirmed"] = True
            print("SDK 已确认上电。", flush=True)
        if call(arm.operateMode) != sdk.OperateMode.manual:
            raise RuntimeError("上电后不是手动模式，取消复位")
        if call(arm.operationState) != sdk.OperationState.idle:
            raise RuntimeError("上电后不是空闲状态，取消复位")
        after_power = positions(arm)
        if max(abs(a - b) for a, b in zip(after_power, before)) > CONFIRM_DRIFT_DEG:
            raise RuntimeError("上电期间姿态变化过大，取消复位")
        before = after_power
        record["before_deg"] = before
        max_travel = max(abs(v) for v in before)
        record["max_joint_travel_deg"] = max_travel

        call(arm.setMotionControlMode, sdk.MotionControlMode.NrtCommandMode)
        record["motion_control_mode"] = "NrtCommandMode"
        target = sdk.JointPosition(list(HOME_DEG))
        command = sdk.MoveAbsJCommand(target=target, speed=-1, zone=0)
        command.jointSpeed = JOINT_SPEED
        record["joint_speed"] = JOINT_SPEED
        record["command"] = "MoveAbsJ"
        record["target_deg"] = list(HOME_DEG)
        print("SDK 正在执行 MoveAbsJ 回零……", flush=True)
        record["motion_command_sent"] = True
        call(arm.executeCommand, [command])
        wait_until_home(arm, sdk, before, record)
    except BaseException as exc:
        primary = exc

    cleanup_errors = []
    if record.get("motion_command_sent") and not record.get("motion_finished"):
        record["stop_ok"] = False
        print("正在停止并等待机器人空闲……", flush=True)
        try:
            call(arm.stop)
            record["stop_ok"] = True
        except BaseException as exc:
            message = f"stop 失败：{type(exc).__name__}: {exc}"
            record["stop_error"] = message
            cleanup_errors.append(message)
        idle = False
        while True:
            try:
                if call(arm.operationState) == sdk.OperationState.idle:
                    idle = True
                    break
            except BaseException as exc:
                cleanup_errors.append(f"读取停止状态失败：{type(exc).__name__}: {exc}")
                break
            time.sleep(POLL_INTERVAL_S)
        record["idle_after_stop"] = idle
        if not idle:
            cleanup_errors.append("stop 后未确认 OperationState.idle")

    # 复位脚本执行到这一步时统一下电（无论初始是上电还是下电）。
    record["sdk_power_off_requested"] = True
    print("正在通过 SDK 下电……", flush=True)
    try:
        call(arm.setPowerState, False)
        wait_for_power(arm, sdk, sdk.PowerState.off)
        record["sdk_power_off_confirmed"] = True
        record["power_after_cleanup"] = str(sdk.PowerState.off)
        print("SDK 已确认下电。", flush=True)
    except BaseException as exc:
        message = f"下电失败：{type(exc).__name__}: {exc}"
        record["sdk_power_off_error"] = message
        cleanup_errors.append(message)

    if cleanup_errors:
        record["cleanup_errors"] = cleanup_errors
        message = "清理未完成：" + "；".join(cleanup_errors)
        if primary is not None:
            print(message, file=sys.stderr)
            raise primary
        raise RuntimeError(message)
    if primary is not None:
        raise primary
    print(f"复位完成：最大零位偏差 {record['max_home_error_deg']:.5f}°，已确认空闲并下电。", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.parse_args()
    stamp = datetime.now().astimezone()
    record = dict(time=stamp.isoformat(), ip=RIGHT_IP, execute=True, joint_speed=JOINT_SPEED,
                  home_deg=list(HOME_DEG), motion_command_sent=False)
    EVIDENCE.mkdir(exist_ok=True)
    output = EVIDENCE / stamp.strftime("AR5_right_reset_%Y%m%d_%H%M%S_%f.json")
    with output.open("x", encoding="utf-8") as log:
        try:
            sys.path.insert(0, str(SDK))
            with os.add_dll_directory(str(SDK)):
                import xCoreSDK_python as sdk
                arm = sdk.xMateErProRobot()
                arm.connectToRobot(RIGHT_IP)
                try:
                    reset(arm, sdk, record)
                finally:
                    call(arm.disconnectFromRobot)
            record["success"] = True
        except BaseException as exc:
            record.update(success=False, error=f"{type(exc).__name__}: {exc}")
            raise
        finally:
            json.dump(record, log, indent=2, ensure_ascii=False, allow_nan=False)
            print(f"记录：{output}", flush=True)


if __name__ == "__main__":
    try:
        main()
    except (Exception, KeyboardInterrupt) as exc:
        sys.exit(f"未完成：{exc or type(exc).__name__}。请立即确认设备已停止；若有危险按现场急停。")
