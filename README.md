# AR5 × SO101 遥操作

用 SO101 主臂实时遥操作珞石 AR5 右臂的 Windows / Python 示例。

仓库只包含三个可直接运行的入口脚本和最少的安装说明；不包含厂商 SDK 二进制、测试记录、照片、日志或内部文档。

## 文件

| 脚本 | 用途 |
|---|---|
| `scripts/so101_ar5_teleop.py` | SO101 → AR5 遥操作；默认启动自动对齐、50 Hz ServoJ 跟随、速度/软限位/跟踪误差/失联保护 |
| `scripts/ar5_reset.py` | 直接 `MoveAbsJ` 将 AR5 七轴复位到全零并下电 |
| `scripts/ar5_drag_record_lock.py` | AR5 手拖；按回车记录姿态并用 ServoJ 主动保持；再按回车或 Ctrl+C 释放并下电 |

三个脚本均为自包含文件，只依赖标准库、下方列出的第三方包和 AR5 厂商 SDK。

## 已验证环境

- Windows 10/11 x64，Python **3.12 x64**
- 珞石 AR5-5_0.7R-W4C4A2 右臂，控制器 `3.2.1.C224.20260731`
- 珞石 xCore SDK for Python **0.7.1**（Windows）
- SO101 Leader 主臂：6× Feetech STS3215，经 USB-Enhanced-SERIAL CH343 接入，`COM3`，1,000,000 baud
- AR5 网口：机器人 `192.168.1.160`，Windows 主机固定地址 `192.168.1.100`（同一网段）

## 安装

```powershell
git clone https://github.com/Dukiyaaa/AR5.git
Set-Location AR5
py -3.12 -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
```

`requirements.txt`：

- `feetech-servo-sdk==1.0.0`
- `pyserial==3.5`

### AR5 SDK

从珞石官方获取与控制器版本匹配的 **xCoreSDK-Python-0.7.1 Windows** 包（第三方二进制未随仓库分发），并放到：

```text
vendor/xCoreSDK-Python-0.7.1/Release/windows/
  xCoreSDK.dll
  xCoreSDK_python.cp312-win_amd64.pyd
  xCoreSDK_python/          # .pyi 桩文件等
```

脚本会从这个相对路径加载 SDK。Python 必须为 64 位 3.12，才能导入 `cp312-win_amd64.pyd`。

### 网络与串口

- 给连接 AR5 的 Windows 网卡配置静态 IPv4 `192.168.1.100/24`；机器人侧为 `192.168.1.160`。
- 若地址不同，修改各脚本顶部的 `RIGHT_IP` / `LOCAL_IP` / `SDK`。
- SO101 默认 `COM3`、1 Mbps，可用 `--port COMx` 覆盖遥操作脚本的串口；波特率用 `--baud`。
- SO101 全程只读，扭矩保持关闭；脚本不写舵机寄存器，标定值直接从舵机 EEPROM 读取。

## 运行

在当前工作目录为仓库根目录时执行。第一次在新环境使用建议先不带运动地检查环境，并先看 `--help`。

### 1. 遥操作

启动前：AR5 应为手动、空闲、下电；工作区内无人及障碍物；急停可立即按下。

```powershell
.\.venv\Scripts\python.exe -X utf8 .\scripts\so101_ar5_teleop.py --lock-joints 1
```

- 默认先读取 SO101 当前姿态，用内置参考配对平滑预摆 AR5（默认 5 秒），之后按相对增量 1:1 跟随。
- `--lock-joints 1` 将 AR5 J1 保持在启动角度，不参与预摆/跟随。
- 运行到 `Ctrl+C`；退出时停 ServoJ、切回非实时/手动并下电。
- 不想启动预摆时加 `--no-align-on-start`。
- 程序默认会切自动模式并通过 SDK 上电，这是真机运动，不是离线仿真。

当前默认映射：

| SO101 舵机/字段 | AR5 关节 | 增益 / 方向 |
|---|---|---:|
| ID1 `shoulder_pan` | J2（A2 肩部俯仰） | +1.0 |
| ID3 `elbow_flex` | J4（A4 肘部屈伸） | +1.0 |
| ID4 `wrist_flex` | J6（A6 手腕俯仰） | +1.0 |
| ID5 `wrist_roll` | J7（A7 末端法兰滚转） | +1.0 |
| ID2 `shoulder_lift`、ID6 `gripper` | 不映射 | — |

AR5 J3/J5 固定；J1 由 `--lock-joints 1` 锁定。

默认保护：最大关节速度 60°/s；仅受 AR5 软限位（内缩 0.5°）约束；跟踪误差 >15° 持续 0.5 秒停止；控制循环停顿 >0.25 秒停止；实时网络容差 80%，ServoJ `T=0.02s, lookahead=0.02s, Kp=0.05`。

### 2. 复位

```powershell
.\.venv\Scripts\python.exe -X utf8 .\scripts\ar5_reset.py
```

AR5 必须在手动模式、空闲且软限位启用。脚本会直接 `MoveAbsJ` 回七轴零位（水平展开姿态），速度比例 100%，完成后自动下电。运行前务必清空运动范围。

### 3. 手拖、记录和锁定

```powershell
.\.venv\Scripts\python.exe -X utf8 .\scripts\ar5_drag_record_lock.py
```

1. 脚本以关节空间自由拖动方式使 AR5 上电，可手掰各关节。
2. 摆好后在终端按 **回车**：立即记录七轴角度，然后关闭拖动、重新上电并进入 50 Hz ServoJ 位置保持。
3. 再按回车或 `Ctrl+C` 释放并下电。

可选 `--hold-seconds N` 自动保持 N 秒后释放。保持点若被手拖到软限位外一点点，脚本会先在软限位内回夹 0.25°；拖动时不要强迫机械臂越过行程。

## 启动对齐参考值

`so101_ar5_teleop.py` 的默认启动对齐使用一组实机标定参考（SO101 为标定绝对角度，AR5 为七轴角度）：

```text
SO101: shoulder_pan=18.022, shoulder_lift=-89.802, elbow_flex=119.956,
       wrist_flex=97.187, wrist_roll=35.648, gripper=49.551 (deg)
AR5:   J1..J7 = [177, -84, 84, 144, -9, 59, -7] (deg)
```

该参考与这台 SO101 的标定、这台 AR5 的安装和零点绑定。换另一台设备/重新标定后，先加 `--no-align-on-start` 只做相对跟随，或把脚本顶部的 `SO101_ALIGNMENT_REF_DEG` / `AR5_ALIGNMENT_REF_DEG` 改成新设备同时记录的一对姿态再使用启动对齐。

## 调试提示

- AR5 实时接口必须显式传本机 IP（`connectToRobot(robot_ip, local_ip)`），且每周期要排空实时状态队列再读最新 `q_m`；两处脚本均已处理。
- 运行遥操作时不要让 Windows 控制台进入文字选择/暂停状态，否则进程会被挂起。脚本检测到控制循环间隔 >0.25 秒会主动停机，但这不能代替操作中的看护。
- 机器人运动具有造成碰撞、挤压和损坏的风险。仅由具备现场安全条件的人员在急停可及、工作区清空时运行；不要用于无人值守场景。
