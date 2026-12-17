"""AR5 右臂：进入手拖 → 按回车记录当前姿态 → 实时伺服锁住该姿态。

使用流程（在交互式 PowerShell 中运行）：
  1. 启动后进入关节空间自由拖动、自动上电；
  2. 用手把 AR5 摆到想要的位置；
  3. 摆好后直接按回车：脚本立刻记录当时的七轴角度并保存证据；
  4. 脚本关闭拖动并进入 50Hz 实时位置保持，把目标锁在记录角度；
  5. 需要释放时再按回车或 Ctrl+C：停止伺服、回 NRT/手动并下电。
"""
import argparse
import json
import math
import os
import sys
import time
import statistics
from datetime import datetime, timedelta
from pathlib import Path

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


call = read


def vector_double(arm, sdk, field, size):
    value = sdk.PyTypeVectorDouble()
    status = arm.getStateData(field, value, size)
    if status != 0:
        raise RuntimeError(f"getStateData({field}) 返回 {status}")
    return list(value.content())


EVIDENCE = Path(__file__).resolve().parents[1] / "evidence"
STOP_FLAG = EVIDENCE / ".release_pose_lock"
HOLD_TRACK_ERROR_LIMIT_DEG = 2.0
ACTIVE_HOLD_SOFT_MARGIN_DEG = 0.25
NUDGE_JOINT_SPEED = 0.05
NUDGE_TOL_DEG = 0.1


def save_record(record, output):
    tmp = output.with_suffix(output.suffix + ".tmp")
    tmp.write_text(json.dumps(record, ensure_ascii=False, indent=2, allow_nan=False), encoding="utf-8")
    os.replace(tmp, output)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--hold-seconds", type=float, default=0.0,
                        help="锁定后保持秒数；0=直到再按回车/Ctrl+C")
    args = parser.parse_args()
    stamp = datetime.now().astimezone()
    record = dict(time=stamp.isoformat(), ip=RIGHT_IP, local_ip=LOCAL_IP,
                  mode="drag_record_and_active_hold", locked=False,
                  hold_seconds_limit=args.hold_seconds, samples=[])
    EVIDENCE.mkdir(exist_ok=True)
    try:
        STOP_FLAG.unlink()
    except FileNotFoundError:
        pass
    output = EVIDENCE / stamp.strftime("AR5_right_lock_%Y%m%d_%H%M%S_%f.json")
    primary = None
    cleanup_errors = []
    arm = None
    sdk = None
    rt = None
    drag_active = False
    receive_started = servo_started = move_started = False
    soft_disabled_temporarily = False
    try:
        sys.path.insert(0, str(SDK))
        with os.add_dll_directory(str(SDK)):
            import xCoreSDK_python as sdk_module
            sdk = sdk_module
            arm = sdk.xMateErProRobot()
            arm.connectToRobot(RIGHT_IP, LOCAL_IP)
            info = call(arm.robotInfo)
            mode, state, power = call(arm.operateMode), call(arm.operationState), call(arm.powerState)
            record.update(model=info.type, controller=info.version, sdk=arm.sdkVersion(),
                          mode_before=str(mode), state_before=str(state), power_before=str(power))
            print("初始:", info.type, info.version, mode, state, power, flush=True)
            if info.type != MODEL or info.joint_num != 7:
                raise RuntimeError(f"设备不符：{info.type}/{info.joint_num}")
            if mode != sdk.OperateMode.manual or state != sdk.OperationState.idle:
                raise RuntimeError("起始必须手动且空闲")
            if power not in (sdk.PowerState.off, sdk.PowerState.on):
                raise RuntimeError(f"安全状态异常：{power}")
            raw_limits = sdk.PyTypeVectorArrayDouble2()
            if not call(arm.getSoftLimit, raw_limits):
                raise RuntimeError("软限位未启用")
            limits = raw_limits.content()
            soft_deg = [[math.degrees(limits[i][0]), math.degrees(limits[i][1])] for i in range(7)]
            record["soft_limits_deg"] = soft_deg

            ec = {}
            arm.enableDrag(int(sdk.DragParameterSpace.jointSpace),
                           int(sdk.DragParameterType.freely), ec, True)
            record["enableDrag"] = dict(ec)
            drag_active = ec.get("ec") == 0
            print("enableDrag:", ec, flush=True)
            if not drag_active:
                raise RuntimeError(f"enableDrag 失败：{ec}")
            save_record(record, output)
            print("\n拖动模式已开启，电机自动上电。现在用手把 AR5 摆到想要的姿态。", flush=True)
            print(">>> 摆好后直接按【回车】：记录此刻七轴角度并主动锁住姿态。 <<<\n", flush=True)
            input()
            # 回车后的第一件事：立即采样此刻角度（此时仍处在拖动保持中）。
            q_lock_rad = list(call(arm.jointPos)[:7])
            q_raw_deg = [math.degrees(v) for v in q_lock_rad]
            # 拖动允许把关节拉到软限位边缘外一点点；实时伺服不允许目标/实际越过软限位。
            # 记录原始手拖角度，但主动锁定的目标回夹到软限位内 0.25°，只差零点几度。
            q_lock_deg = []
            for i in range(7):
                lo = soft_deg[i][0] + ACTIVE_HOLD_SOFT_MARGIN_DEG
                hi = soft_deg[i][1] - ACTIVE_HOLD_SOFT_MARGIN_DEG
                q_lock_deg.append(max(lo, min(hi, q_raw_deg[i])))
            q_lock_rad = [math.radians(v) for v in q_lock_deg]
            flange = call(arm.posture, sdk.CoordinateType.flangeInBase)
            record.update(locked=True, recorded_raw_joint_deg=q_raw_deg,
                          soft_limit_clip_deg=[q_lock_deg[i] - q_raw_deg[i] for i in range(7)],
                          active_hold_margin_deg=ACTIVE_HOLD_SOFT_MARGIN_DEG,
                          locked_joint_deg=q_lock_deg,
                          locked_joint_rad=q_lock_rad,
                          locked_flange_in_base_mm=[flange[0] * 1000, flange[1] * 1000, flange[2] * 1000],
                          locked_flange_rpy_rad=list(flange[3:]))
            save_record(record, output)
            print("已记录手拖当时角度（°）:", [round(v, 4) for v in q_raw_deg], flush=True)
            if any(abs(q_lock_deg[i] - q_raw_deg[i]) > 1e-9 for i in range(7)):
                print("超出软限位安全范围的很小部分已回夹 0.25°，主动锁定目标（°）:",
                      [round(v, 4) for v in q_lock_deg], flush=True)
                print("回夹量（°）:", [round(q_lock_deg[i] - q_raw_deg[i], 4) for i in range(7)], flush=True)
            else:
                print("锁定目标（°）:", [round(v, 4) for v in q_lock_deg], flush=True)
            print("记录：", output, flush=True)

            # 关闭拖动，保持上电，切实时伺服位置保持。
            ec = {}
            arm.disableDrag(ec)
            record["disableDrag"] = dict(ec)
            print("disableDrag:", ec, flush=True)
            if ec.get("ec") != 0:
                raise RuntimeError(f"disableDrag 失败：{ec}")
            drag_active = False
            for _ in range(100):
                if call(arm.operationState) == sdk.OperationState.idle:
                    break
                time.sleep(0.05)
            else:
                raise RuntimeError("关闭拖动后未回到 idle")
            # disableDrag 留下的上电状态不能直接 startMove；先显式下电，
            # 再按已验证顺序：自动模式 -> RtCommand -> 重新上电。
            ec = {}
            arm.setPowerState(False, ec)
            record["power_off_before_relock"] = dict(ec)
            print("先下电再重新进入实时锁定:", ec, flush=True)
            if ec.get("ec") != 0:
                raise RuntimeError(f"锁定前下电失败：{ec}")
            for _ in range(50):
                if call(arm.powerState) == sdk.PowerState.off:
                    break
                time.sleep(0.05)
            else:
                raise RuntimeError("锁定前下电状态未确认")
            # 若拖动把手拖到了软限位边缘外一点点，实际角度也可能越界；直接 startMove
            # 会被实时监控判为“实际轴角度超限”。先用 NRT MoveAbsJ 把关节轻推到
            # 软限位内 0.25° 的同一目标，再做实时主动保持。
            q_now_deg = [math.degrees(v) for v in call(arm.jointPos)[:7]]
            max_to_target = max(abs(q_now_deg[i] - q_lock_deg[i]) for i in range(7))
            record["nudge_needed_deg"] = max_to_target
            if max_to_target > 0.02:
                print(f"关闭拖动后实际角度与锁定目标相差最多 {max_to_target:.4f}°，"
                      "先用 NRT MoveAbsJ 小幅回夹到软限位内。", flush=True)
                out_of_limits = any(
                    q_now_deg[i] < soft_deg[i][0] - 1e-6 or q_now_deg[i] > soft_deg[i][1] + 1e-6
                    for i in range(7))
                if out_of_limits:
                    # 拖动可能把实际轴角带到软限位外零点几度。此时 NRT/RT 都被软限位
                    # 拦截，只对“回夹到内缩0.25°目标”的这一次极慢小运动临时关闭软限位，
                    # 完成后立刻下电并重新启用（保留原值）。
                    ec = {}
                    arm.setSoftLimit(False, ec)
                    record["temporary_disable_soft_limit"] = dict(ec)
                    print("实际角度略超软限位，临时关闭软限位以回夹:", ec, flush=True)
                    if ec.get("ec") != 0:
                        raise RuntimeError(f"临时关闭软限位失败：{ec}")
                    soft_disabled_temporarily = True
                ec = {}
                arm.setMotionControlMode(sdk.MotionControlMode.NrtCommandMode, ec)
                print("nudge setMotionControlMode(NrtCommandMode):", ec, flush=True)
                if ec.get("ec") != 0:
                    raise RuntimeError(f"回夹切 NRT 失败：{ec}")
                ec = {}
                arm.setPowerState(True, ec)
                print("nudge setPowerState(True):", ec, flush=True)
                if ec.get("ec") != 0:
                    raise RuntimeError(f"回夹上电失败：{ec}")
                for _ in range(100):
                    if call(arm.powerState) == sdk.PowerState.on:
                        break
                    time.sleep(0.05)
                else:
                    raise RuntimeError("回夹上电状态未确认")
                nudge_cmd = sdk.MoveAbsJCommand(target=sdk.JointPosition(list(q_lock_rad)),
                                                 speed=-1, zone=0)
                nudge_cmd.jointSpeed = NUDGE_JOINT_SPEED
                call(arm.executeCommand, [nudge_cmd])
                nudge_started = time.perf_counter()
                while True:
                    state_now = call(arm.operationState)
                    now_deg = [math.degrees(v) for v in call(arm.jointPos)[:7]]
                    err = max(abs(now_deg[i] - q_lock_deg[i]) for i in range(7))
                    if state_now == sdk.OperationState.idle and err <= NUDGE_TOL_DEG:
                        break
                    if time.monotonic() - nudge_started > 15.0:
                        try:
                            call(arm.stop)
                        except Exception:
                            pass
                        raise TimeoutError(f"回夹到位超时，当前最大偏差 {err:.4f}°")
                    time.sleep(0.05)
                record["soft_limit_nudge"] = dict(
                    from_deg=q_now_deg, to_deg=[math.degrees(v) for v in call(arm.jointPos)[:7]],
                    joint_speed=NUDGE_JOINT_SPEED,
                    elapsed_s=time.perf_counter() - nudge_started)
                print("NRT 小幅回夹完成，当前七轴（°）:",
                      [round(v, 4) for v in record["soft_limit_nudge"]["to_deg"]], flush=True)
                ec = {}
                arm.setPowerState(False, ec)
                print("回夹后下电:", ec, flush=True)
                for _ in range(100):
                    if call(arm.powerState) == sdk.PowerState.off:
                        break
                    time.sleep(0.05)
                else:
                    raise RuntimeError("回夹后下电状态未确认")
                if soft_disabled_temporarily:
                    ec = {}
                    arm.setSoftLimit(True, ec)
                    record["restore_soft_limit_after_recovery"] = dict(ec)
                    print("恢复软限位:", ec, flush=True)
                    if ec.get("ec") != 0:
                        raise RuntimeError(f"恢复软限位失败：{ec}")
                    limits_check = sdk.PyTypeVectorArrayDouble2()
                    if not call(arm.getSoftLimit, limits_check):
                        raise RuntimeError("恢复后软限位未启用")
                    soft_disabled_temporarily = False
            # 实时 startMove 需要自动模式。
            ec = {}
            arm.setOperateMode(sdk.OperateMode.automatic, ec)
            record["setOperateMode_automatic_for_hold"] = dict(ec)
            print("setOperateMode(automatic):", ec, flush=True)
            if ec.get("ec") != 0:
                raise RuntimeError(f"锁定切自动模式失败：{ec}")
            record["power_after_auto"] = str(call(arm.powerState))
            ec = {}
            arm.setMotionControlMode(sdk.MotionControlMode.RtCommandMode, ec)
            record["setMotionControlMode_Rt"] = dict(ec)
            if ec.get("ec") != 0:
                raise RuntimeError(f"切 RtCommand 失败：{ec}")
            if call(arm.powerState) != sdk.PowerState.on:
                ec = {}
                arm.setPowerState(True, ec)
                record["setPowerState_on_for_hold"] = dict(ec)
                if ec.get("ec") != 0:
                    raise RuntimeError(f"锁定上电失败：{ec}")
                time.sleep(0.2)
                if call(arm.powerState) != sdk.PowerState.on:
                    raise RuntimeError("锁定上电状态未确认")
            rt = arm.getRtMotionController()
            record["controller_type"] = type(rt).__name__
            arm.startReceiveRobotState(timedelta(milliseconds=STATE_PERIOD_MS),
                                       [sdk.RtSupportedFields.jointPos_m])
            receive_started = True
            while not arm.updateRobotState(timedelta(milliseconds=100)):
                pass
            while arm.updateRobotState(timedelta(seconds=0)):
                pass
            q_after_disable = vector_double(arm, sdk, sdk.RtSupportedFields.jointPos_m, 7)
            record["q_after_disable_deg"] = [math.degrees(v) for v in q_after_disable]
            record["disable_to_hold_drift_deg"] = [
                math.degrees(q_after_disable[i] - q_lock_rad[i]) for i in range(7)]
            print("关闭拖动到实时锁定间的角度差（°）:",
                  [round(v, 4) for v in record["disable_to_hold_drift_deg"]], flush=True)
            ec = {}
            rt.setServoJoint(PLAN_PERIOD_S, PLAN_PERIOD_S, 0.0, ec)
            record["setServoJoint"] = dict(ec)
            if ec.get("ec") != 0:
                raise RuntimeError(f"setServoJoint 失败：{ec}")
            servo_started = True
            rt.startMove(sdk.RtControllerMode.jointPosition)
            move_started = True
            record["active_hold_started"] = True
            save_record(record, output)
            print("实时伺服姿态锁定中：目标已固定在记录角度，电机保持上电。", flush=True)

            import msvcrt
            interactive_keys = sys.stdin.isatty()
            target = sdk.JointPosition(list(q_lock_rad))
            started = time.perf_counter()
            next_tick = started
            last_print = started
            commands = 0
            max_drift = [0.0] * 7
            samples = []
            release_reason = None
            while True:
                now = time.perf_counter()
                elapsed = now - started
                if args.hold_seconds > 0 and elapsed >= args.hold_seconds:
                    release_reason = "hold_seconds_elapsed"
                    break
                if STOP_FLAG.exists():
                    release_reason = "stop_flag"
                    break
                if interactive_keys:
                    while msvcrt.kbhit():
                        ch = msvcrt.getwch()
                        if ch in ("\r", "\n"):
                            release_reason = "enter"
                        elif ch == "\x03":
                            release_reason = "ctrl_c"
                if release_reason:
                    break
                drained = 0
                while arm.updateRobotState(timedelta(seconds=0)):
                    drained += 1
                    if drained > 5000:
                        raise RuntimeError("实时状态队列积压异常")
                if rt.hasMotionError():
                    raise RuntimeError("保持期间 AR5 报告实时运动错误")
                measured = vector_double(arm, sdk, sdk.RtSupportedFields.jointPos_m, 7)
                measured_deg = [math.degrees(v) for v in measured]
                drift = [measured_deg[i] - q_lock_deg[i] for i in range(7)]
                for i in range(7):
                    max_drift[i] = max(max_drift[i], abs(drift[i]))
                if max(abs(v) for v in drift) > HOLD_TRACK_ERROR_LIMIT_DEG:
                    raise RuntimeError(
                        f"锁定保持漂移 {max(abs(v) for v in drift):.3f}° 超过 {HOLD_TRACK_ERROR_LIMIT_DEG}°")
                t0 = time.perf_counter()
                rt.sendCommand(target)
                send_ms = (time.perf_counter() - t0) * 1000.0
                commands += 1
                if not samples or elapsed - samples[-1]["t"] >= 0.2:
                    samples.append(dict(t=round(elapsed, 3),
                                        joints_deg=[round(v, 4) for v in measured_deg],
                                        max_abs_drift_deg=round(max(abs(v) for v in drift), 4),
                                        send_ms=round(send_ms, 3)))
                if now - last_print >= 1.0:
                    last_print = now
                    print(f"锁定中 {elapsed:6.1f}s 最大漂移 {max(abs(v) for v in drift):.4f}° "
                          f"J1..J7=[{', '.join(f'{v:.2f}' for v in measured_deg)}]", flush=True)
                next_tick += PLAN_PERIOD_S
                wait = next_tick - time.perf_counter()
                if wait > 0:
                    time.sleep(wait)
                else:
                    next_tick = time.perf_counter()
            record.update(active_hold_elapsed_s=time.perf_counter() - started,
                          active_hold_commands=commands,
                          active_hold_max_drift_deg=max_drift,
                          active_hold_samples=samples,
                          release_reason=release_reason or "unknown")
            print("主动锁定结束，原因:", record["release_reason"], flush=True)
    except KeyboardInterrupt:
        record["release_reason"] = "ctrl_c"
        print("\n收到 Ctrl+C，结束并下电。", flush=True)
    except EOFError:
        record["release_reason"] = "stdin_eof_before_lock"
        print("\n输入结束，未锁定。", flush=True)
    except BaseException as exc:
        primary = exc
        record["error"] = repr(exc)
        print("异常:", type(exc).__name__, repr(exc), flush=True)
    finally:
        if drag_active and arm is not None:
            # 拖动中断网时断开重连重试，避免电机留在拖动/上电状态。
            disabled = False
            attempts = []
            for attempt in range(6):
                try:
                    ec = {}
                    arm.disableDrag(ec)
                    attempts.append(dict(ec))
                    print(f"disableDrag 重试 {attempt + 1}:", ec, flush=True)
                    if ec.get("ec") == 0:
                        disabled = True
                        break
                except BaseException as exc:
                    attempts.append({"exception": repr(exc)})
                try:
                    arm.disconnectFromRobot({})
                except BaseException:
                    pass
                time.sleep(0.5)
                try:
                    arm = sdk.xMateErProRobot()
                    arm.connectToRobot(RIGHT_IP, LOCAL_IP)
                except BaseException as exc:
                    attempts.append({"reconnect_error": repr(exc)})
            record["drag_cleanup_attempts"] = attempts
            if not disabled:
                cleanup_errors.append("disableDrag 重试失败")
        if rt is not None:
            if servo_started:
                try:
                    rt.stopServoJoint()
                except BaseException as exc:
                    cleanup_errors.append(f"stopServoJoint: {exc!r}")
            if move_started:
                try:
                    rt.stopMove()
                except BaseException as exc:
                    cleanup_errors.append(f"stopMove: {exc!r}")
        if receive_started and arm is not None:
            try:
                arm.stopReceiveRobotState()
            except BaseException as exc:
                cleanup_errors.append(f"stopReceiveRobotState: {exc!r}")
        if arm is not None and sdk is not None:
            try:
                ec = {}
                arm.setMotionControlMode(sdk.MotionControlMode.NrtCommandMode, ec)
                record["restore_Nrt"] = dict(ec)
            except BaseException as exc:
                cleanup_errors.append(f"restore Nrt: {exc!r}")
            try:
                ec = {}
                arm.setOperateMode(sdk.OperateMode.manual, ec)
                record["restore_manual"] = dict(ec)
            except BaseException as exc:
                cleanup_errors.append(f"restore manual: {exc!r}")
            try:
                ec = {}
                arm.setPowerState(False, ec)
                record["power_off_after"] = dict(ec)
            except BaseException as exc:
                cleanup_errors.append(f"power off after: {exc!r}")
            if soft_disabled_temporarily:
                restored = False
                for attempt in range(3):
                    try:
                        ec = {}
                        arm.setSoftLimit(True, ec)
                        print(f"清理时恢复软限位尝试 {attempt + 1}:", ec, flush=True)
                        check = sdk.PyTypeVectorArrayDouble2()
                        if ec.get("ec") == 0 and call(arm.getSoftLimit, check):
                            restored = True
                            break
                    except BaseException as exc:
                        print("恢复软限位异常:", repr(exc), flush=True)
                    time.sleep(0.3)
                record["restore_soft_limit_in_cleanup"] = restored
                if restored:
                    soft_disabled_temporarily = False
                else:
                    cleanup_errors.append("软限位未恢复，必须现场检查")
            try:
                record["mode_after"] = str(call(arm.operateMode))
                record["state_after"] = str(call(arm.operationState))
                record["power_after"] = str(call(arm.powerState))
                record["joints_after_deg"] = [math.degrees(v) for v in call(arm.jointPos)[:7]]
                print("after:", record["mode_after"], record["state_after"], record["power_after"],
                      [round(v, 3) for v in record["joints_after_deg"]], flush=True)
            except BaseException as exc:
                cleanup_errors.append(f"read after: {exc!r}")
            try:
                ec = {}
                arm.disconnectFromRobot(ec)
                record["disconnect"] = dict(ec)
            except BaseException as exc:
                cleanup_errors.append(f"disconnect: {exc!r}")
        if cleanup_errors:
            record["cleanup_errors"] = cleanup_errors
        record["success"] = primary is None and not cleanup_errors
        record["end_time"] = datetime.now().astimezone().isoformat()
        save_record(record, output)
        print("记录:", output, flush=True)
        if record.get("locked"):
            print("锁定姿态（°）:", [round(v, 4) for v in record["locked_joint_deg"]], flush=True)
    if primary is not None or cleanup_errors:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
