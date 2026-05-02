# Qnbot Python SDK 使用说明

修订日期：2026-04-27

本文面向上位机开发和联调人员，说明如何使用 `qnbot_sdk_v1.2/` 目录下的 Qnbot Python SDK 与设备通信。SDK 同时支持 QnTP 请求响应、legacy 遥测流解析，以及 Wireless 配对与配置接口。

## 0. 机型支持矩阵

| 设备类型(device_type) | 设备名称 | QnTP 覆盖说明 |
|------|------|------|
| `0x0101` | `Qnbot Exo Std` | 覆盖 `System/DeviceProfile/Telemetry/Encoder/Handset/Imu/Haptics`，通常不包含 Wireless(`0x84`) |
| `0x0102` | `Qnbot Exo Plus` | 覆盖与 `0x0101` 类似，通常不包含 Wireless(`0x84`) |
| `0x0103` | `Qnbot Exo Plus Wireless / RF` | 在 `std/plus` 基础上额外支持 `Wireless(0x84)`，并支持 `System.Status(0x03)`、`System.EnterDfu(0x80)` |

机型 QnTP 差异说明：

- 三个机型均覆盖 IMU 输出总开关消息：`Imu.SetOutputEnable(0x20)` 和 `Imu.GetOutputEnable(0x21)`。
- `0x0101` 与 `0x0102` 的基础 QnTP 消息集合通常一致。
- `0x0103` 通常为超集，支持 Wireless 配对/配置链路和系统扩展消息。

## 1. 文件组成

| 文件 | 用途 |
|------|------|
| `qnbot_sdk.py` | Python SDK 主库，提供串口连接、协议组帧解析和高层 API。 |
| `qnbot_cli.py` | CLI 入口脚本。 |
| `cli_utils.py` | CLI 交互逻辑和输出格式。 |

推荐直接使用 `qnbot_sdk_v1.2/` 目录下文件进行联调。若需要发布独立 SDK 包，请同步复制 `qnbot_sdk.py`、`qnbot_cli.py`、`cli_utils.py` 和本文档。

## 2. 环境准备

要求：

- Python 3.8+
- 串口依赖 `pyserial`
- Windows 使用 `COMx` 端口，Linux/macOS 使用 `/dev/ttyACM0`、`/dev/tty.usbmodemXXXX` 等端口名

安装依赖：

```bash
pip install pyserial
```

在项目内运行 CLI 时：

```bash
cd qnbot_sdk_v1.2
python qnbot_cli.py --port COM5
```

Linux/macOS 示例：

```bash
cd qnbot_sdk_v1.2
python qnbot_cli.py --port /dev/ttyACM0
```

## 3. 快速开始

最小 Python 示例：

```python
from qnbot_sdk import QnbotClient

with QnbotClient(port="COM5", baudrate=2_000_000) as client:
    ver = client.get_system_version()
    st = client.get_system_status()
    print(f"type=0x{ver.device_type:04X} battery={st.battery_mv}mV/{st.battery_percent}%")
```

常用初始化参数：

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `port` | 必填 | 串口路径，例如 `COM5` 或 `/dev/ttyACM0`。 |
| `baudrate` | `2_000_000` | 串口波特率。USB CDC 场景通常不敏感。 |
| `protocol_mode` | `auto` | 解析模式：`auto`、`legacy`、`qntp`。 |
| `read_timeout` | `0.02` | 串口读取超时，单位秒。 |
| `dispatch_queue_size` | `2048` | 回调分发队列容量。 |

## 4. CLI 使用

启动交互式 CLI：

```bash
python qnbot_cli.py --port COM5
```

常用启动参数：

```bash
python qnbot_cli.py --port COM5 --debug
python qnbot_cli.py --port COM5 --telemetry-print
python qnbot_cli.py --port COM5 --protocol-mode qntp
python qnbot_cli.py --port COM5 --no-interactive --duration 10
```

进入 CLI 后输入 `help` 查看命令。当前支持：

| 命令 | 说明 |
|------|------|
| `sys.version` | 获取系统版本基础信息（不含状态扩展字段）。 |
| `sys.status` | 获取系统状态扩展信息（电池、无线链路、SN、设备名）。 |
| `sys.caps` | 获取能力位图。 |
| `sys.dfu` | 请求进入系统 DFU。 |
| `telemetry on/off` | 开关遥测打印。 |
| `telemetry mode line/stream` | 切换遥测输出模式。 |
| `enc.list` | 获取编码器列表。 |
| `enc.info <ch>` | 获取单个编码器信息。 |
| `enc.zero.get <ch>` | 获取编码器零位。 |
| `enc.zero.set_here <ch>` | 将当前位置设为零位。 |
| `enc.zero.set <ch> <zero_value>` | 设置编码器零位值。 |
| `imu.list` | 获取 IMU 列表。 |
| `imu.info <idx>` | 获取单个 IMU 信息。 |
| `imu.mag.start <idx>` | 开始 IMU 磁力计校准。 |
| `imu.mag.finish <idx>` | 结束 IMU 磁力计校准并保存。 |
| `imu.output.get` | 获取全局 IMU 运行时输出总开关状态。 |
| `imu.output.set <0|1> [persist]` | 设置全局 IMU 输出总开关，`persist` 可选 `0/1`，默认 `1` 写入 Flash。 |
| `wl.status` | 获取 Wireless 状态。 |
| `wl.pair.start [role]` | 启动 Wireless 配对，`role` 可选 `master`、`slave`、`direct`。 |
| `wl.pair.wait [timeout_s]` | 等待配对流程进入终态。 |
| `wl.pair.run [role] [timeout_s]` | 启动配对并等待终态。 |
| `wl.pair.cancel` | 取消 Wireless 配对。 |
| `wl.reset` | 复位 Wireless 模块。 |
| `wl.config.enter` | 进入 Wireless 配置态。 |
| `wl.config.exit` | 退出 Wireless 配置态。 |
| `wl.stream <enable>` | 设置 Wireless 透传开关，`enable` 可选 `0` 或 `1`。 |
| `wl.push <freq>` | 设置 Wireless 推送频率档位，`freq` 可选 `2` 或 `4`。 |
| `wl.result <0..5> [peer_name]` | 写入配对结果和对端设备名。 |
| `stats` | 查看解析统计。 |

配对 CLI 示例：

```text
wl.status
wl.pair.run slave 35
wl.status
```

`wl.pair.start` 的返回值只代表命令已受理，最终结果需要通过 `wl.pair.wait` 或 `wl.status` 判断。`role` 省略时沿用固件默认角色。

## 5. 常用 Python API

### 5.1 System

```python
with QnbotClient(port="COM5") as client:
    version = client.get_system_version()
    status = client.get_system_status()
    caps = client.get_system_capabilities()
```

`SystemVersionInfo` 主要字段：

| 字段 | 说明 |
|------|------|
| `status_code` | 状态码。 |
| `proto_major/proto_minor` | 协议版本。 |
| `device_type` | 设备类型。 |
| `platform/revision/feature/build` | 固件版本字段。 |

`SystemStatusInfo` 主要字段：

| 字段 | 说明 |
|------|------|
| `status_code` | 状态码。 |
| `battery_mv` | 电池电压，单位 mV。 |
| `battery_percent` | 电量百分比，`0xFF` 表示充电中或有线供电。 |
| `wireless_link_state` | Wireless 链路状态，`0/1`。 |
| `serial` | 设备 SN，原始 bytes。 |
| `device_name` | 设备名。 |

进入 DFU：

```python
status = client.enter_system_dfu()
print(f"DFU status=0x{status:02X}")
```

### 5.2 Encoder

```python
with QnbotClient(port="COM5") as client:
    enc_list = client.get_encoder_info_list()
    info = client.get_encoder_info(0)
    zero = client.get_encoder_zero_value(0)

    set_here = client.set_encoder_zero_here(0)
    set_value = client.set_encoder_zero_value(0, 8192)
```

说明：

- `channel_index` 为编码器通道号。
- `set_encoder_zero_here()` 当前主线固件返回 4 字节，历史固件可能额外返回 `angle_raw`，SDK 已做兼容。
- `set_encoder_zero_value()` 的 `zero_value` 范围建议保持在 `0~16383`。

### 5.3 IMU

```python
with QnbotClient(port="COM5") as client:
    imu_list = client.get_imu_info_list()
    imu0 = client.get_imu_info(0)

    client.imu_mag_calibrate(0, 0x01)  # 开始校准
    # 缓慢绕 X/Y/Z 轴旋转设备
    client.imu_mag_calibrate(0, 0x02)  # 结束并保存

    client.set_imu_output_enable(0, persist=True)  # 关闭全部 IMU 输出并持久化
    state = client.get_imu_output_enable()         # 读取全局 IMU 输出总开关状态
```

`imu_mag_calibrate()` 的 `action`：

| 值 | 说明 |
|----|------|
| `0x01` | 开始磁力计校准。 |
| `0x02` | 结束磁力计校准并保存。 |

`set_imu_output_enable()` / `get_imu_output_enable()` 返回 `ImuOutputEnableResult`：

| 字段 | 说明 |
|------|------|
| `status_code` | 通用状态码，`0x00` 表示成功。 |
| `enable` | 当前 RAM 运行时全局总开关状态，`0=关闭`，`1=开启`。 |
| `persisted` | Flash 持久化状态或持久化是否完成。 |
| `capability_mask` | IMU 编译能力位图，`bit0=IMU0`，`bit1=IMU1`。 |
| `error_code` | `0=无错误`，`1=Flash 写入失败`，`2=固件无 IMU 能力`。 |

说明：

- `persist=True` 会请求固件写入 Flash，重启后保持全局 IMU 输出总开关。
- 关闭 IMU 是"上报级开关"，不会停止 UART/WIT 初始化或底层接收。
- 关闭后旧协议实时流 payload 缩短为 48 字节基础数据；打开后按编译能力恢复 IMU 数据长度；`imu.list` 不再列出 IMU。

## 6. Wireless 配对与配置

### 6.1 状态字段

```python
st = client.get_wireless_status_info()
print(st.pairing_busy, st.pair_step, st.pair_result, st.paired_device_name)
```

`WirelessStatusInfo` 主要字段：

| 字段 | 说明 |
|------|------|
| `status_code` | 状态码。 |
| `pairing_busy` | 配对流程是否忙，`0/1`。 |
| `pair_step` | 配对状态机阶段。 |
| `pair_result` | 配对结果。 |
| `in_config_mode` | 是否处于配置态。 |
| `link_state` | Wireless 链路引脚状态。 |
| `passthrough_enabled` | 透传开关。 |
| `push_freq_option` | 推送频率档位。 |
| `local_device_name` | 本机设备名。 |
| `paired_device_name` | 已配对设备名。 |

`pair_result` 枚举：

| 常量 | 值 | 说明 |
|------|----|------|
| `WIRELESS_PAIR_RESULT_NONE` | `0` | 无结果。 |
| `WIRELESS_PAIR_RESULT_RUNNING` | `1` | 配对进行中。 |
| `WIRELESS_PAIR_RESULT_OK` | `2` | 配对成功。 |
| `WIRELESS_PAIR_RESULT_TIMEOUT` | `3` | 配对超时。 |
| `WIRELESS_PAIR_RESULT_CANCELED` | `4` | 已取消。 |
| `WIRELESS_PAIR_RESULT_ERROR` | `5` | 配对错误。 |

`pair_step` 枚举：

| 常量 | 值 |
|------|----|
| `WIRELESS_PAIR_STEP_IDLE` | `0` |
| `WIRELESS_PAIR_STEP_PREPARE` | `1` |
| `WIRELESS_PAIR_STEP_SET_NAME` | `2` |
| `WIRELESS_PAIR_STEP_SET_ROLE` | `3` |
| `WIRELESS_PAIR_STEP_REPREPARE` | `4` |
| `WIRELESS_PAIR_STEP_SEND_CMD` | `5` |
| `WIRELESS_PAIR_STEP_WAIT_PEER` | `6` |
| `WIRELESS_PAIR_STEP_FINISHING` | `7` |

### 6.2 推荐配对流程

最省心的方式是直接启动并等待终态：

```python
from qnbot_sdk import (
    QnbotClient,
    WIRELESS_ROLE_SLAVE,
    WIRELESS_PAIR_RESULT_OK,
)

with QnbotClient(port="COM5") as client:
    result = client.wireless_pair_start_and_wait(
        role_mode=WIRELESS_ROLE_SLAVE,
        timeout=35.0,
        poll_interval=0.3,
    )

    final = result.final_status
    print(f"accepted=0x{result.accepted_status:02X}")
    print(f"elapsed={result.elapsed_s:.2f}s")
    print(f"pair_result={final.pair_result}, peer={final.paired_device_name}")

    if final.pair_result != WIRELESS_PAIR_RESULT_OK:
        raise RuntimeError("Wireless pairing did not finish successfully")
```

角色模式：

| 常量 | 值 | 说明 |
|------|----|------|
| `WIRELESS_ROLE_MASTER` | `0` | 主模式。 |
| `WIRELESS_ROLE_SLAVE` | `1` | 从模式。 |
| `WIRELESS_ROLE_DIRECT_PAIR` | `2` | 直接配对，跳过设置名称和角色步骤。 |

分步流程：

```python
from qnbot_sdk import QnbotClient, WIRELESS_ROLE_MASTER

with QnbotClient(port="COM5") as client:
    ack = client.wireless_pair_start(role_mode=WIRELESS_ROLE_MASTER)
    print(f"PairStart status=0x{ack.status_code:02X}")

    final = client.wait_wireless_pair_result(timeout=35.0, poll_interval=0.3)
    print(final.pair_result, final.paired_device_name)
```

注意：`wireless_pair_start()` 返回 `OK` 只表示固件已受理配对命令，不表示最终配对成功。最终结果以 `wait_wireless_pair_result()` 或 `get_wireless_status_info()` 的 `pair_result` 为准。

### 6.3 取消配对

```python
ack = client.wireless_pair_cancel()
print(f"PairCancel status=0x{ack.status_code:02X}")

final = client.wait_wireless_pair_result(timeout=5.0, poll_interval=0.2)
print(final.pair_result)
```

### 6.4 配置态和模块复位

```python
client.wireless_enter_config()
st = client.get_wireless_status_info()
print(st.in_config_mode)

client.wireless_exit_config()
client.wireless_reset()
```

配对进行中调用 `Reset/EnterConfig/ExitConfig`，固件可能返回 `STATUS_BUSY`。

### 6.5 透传和推送频率

```python
client.wireless_set_stream_config(1)  # 1=开启透传，0=关闭透传
client.wireless_set_push_freq(4)      # 仅支持 2 或 4
```

说明：

- `wireless_set_stream_config()` 仅允许 `0/1`。
- `wireless_set_push_freq()` 当前固件仅允许 `2/4`，对应约 `2ms/4ms`。
- 推送频率设置会写入 Flash，重启后仍应保持。

### 6.6 写入配对结果

```python
from qnbot_sdk import WIRELESS_PAIR_RESULT_OK

ack = client.wireless_set_pair_result_info(
    WIRELESS_PAIR_RESULT_OK,
    "PEER_DEVICE",
)
print(f"SetPairResultInfo status=0x{ack.status_code:02X}")

st = client.get_wireless_status_info()
print(st.pair_result, st.paired_device_name)
```

说明：

- SDK 默认按标准格式发送：`pair_result(1B) + reserved(3B) + paired_device_name(32B)`。
- `pair_result` 仅允许 `0~5`。
- `paired_device_name` 超过 32 字节会被截断，不足 32 字节会自动补零。
- 当 `pairing_busy=1` 时，固件会返回 `STATUS_BUSY`，避免覆盖正在进行的配对流程。

## 7. 遥测读取

使用回调读取实时遥测：

```python
from qnbot_sdk import QnbotClient, TelemetrySnapshot

def on_telemetry(snap: TelemetrySnapshot) -> None:
    print(snap.arm_joint_left_rad, snap.arm_joint_right_rad)

with QnbotClient(port="COM5") as client:
    client.register_telemetry_callback(on_telemetry)
    input("Press Enter to stop...")
```

`TelemetrySnapshot` 常用字段：

| 字段 | 说明 |
|------|------|
| `joystick_left/right` | 左右手柄原始 4 元组：`[axis_x, axis_y, key_mask, trigger]`。 |
| `arm_joint_left/right` | 左右臂编码器原始值。 |
| `arm_joint_left_rad/right_rad` | 左右臂关节弧度值。 |
| `torso_acc/gyro/quat` | 躯干 IMU 数据。 |
| `extra_acc/gyro/quat` | 附加 IMU 数据。 |
| `format_version` | legacy 数据格式版本。 |

手柄字段说明：

| 索引 | 字段 | 说明 |
|------|------|------|
| `0` | `axis_x` | 摇杆 X 轴原始值。 |
| `1` | `axis_y` | 摇杆 Y 轴原始值。 |
| `2` | `key_mask` | 按键/拨动开关位图。 |
| `3` | `trigger` | 扳机值。 |

`key_mask` 解析规则：

- 基础键 `B0~B4`：`bit0~bit4`，`0=按下`，`1=松开`（active-low）。
- 拨动开关：`bit5`，`1=ON`，`0=OFF`。
- `0x0102 / 0x0103` 机型扩展键：`bit8~bit12` 对应 `X0~X4`，同样采用 active-low。
- `bit6~bit7` 与 `bit13~bit15` 当前保留。

CLI 中会将上述字段显示为：

```text
左手柄: [raw=[1933, 2041, 7999, 4623]] axis=(1933,2041) keys=0x1F3F(-) toggle=ON trigger=4623
```

## 8. 原始 QnTP 帧

需要调试底层协议时，可以注册 QnTP 回调：

```python
from qnbot_sdk import QnbotClient, QnTPFrame

def on_qntp(frame: QnTPFrame) -> None:
    print(frame.msg_type, frame.msg_class, frame.msg_id, frame.seq, frame.payload.hex())

with QnbotClient(port="COM5") as client:
    client.register_qntp_callback(on_qntp)
    client.get_system_version()
```

也可以直接组帧：

```python
from qnbot_sdk import build_qntp_frame, QNTP_MSG_REQUEST, MSGCLASS_SYSTEM, MSGID_SYSTEM_GET_VERSION

frame = build_qntp_frame(
    QNTP_MSG_REQUEST,
    MSGCLASS_SYSTEM,
    MSGID_SYSTEM_GET_VERSION,
    seq=0,
    payload=b"",
)
```

## 9. 状态码

| 常量 | 值 | 说明 |
|------|----|------|
| `STATUS_OK` | `0x00` | 成功。 |
| `STATUS_BAD_PARAM` | `0x01` | 参数非法。 |
| `STATUS_BUSY` | `0x02` | 设备忙。 |
| `STATUS_NOT_READY` | `0x03` | 子系统未就绪。 |
| `STATUS_UNSUPPORTED` | `0x04` | 功能不支持。 |

## 10. 联调检查清单

建议上位机联调按下面顺序验证：

1. `sys.version` 返回基础版本字段；`sys.status` 返回电池、SN、设备名和无线链路状态。
2. `sys.caps` 的能力位图包含 `System/Telemetry/Encoder/IMU/Wireless`。
3. `enc.list` 能返回编码器列表，`enc.zero.get` 能读到零位。
4. `imu.list` 能返回 IMU 状态，`imu.mag.start/finish` 能正常响应。
5. `imu.output.get` 能返回全局 IMU 输出状态，`imu.output.set 0 0` 能临时关闭全部 IMU 输出。
6. `wl.status` 能返回本机名、配对结果和推送频率。
7. `wl.pair.run slave 35` 或 `wl.pair.run master 35` 能进入终态。
8. `wl.push 2` 和 `wl.push 4` 返回 `OK`，重启后 `wl.status` 能回读保持值。
9. `wl.result 2 PEER_DEVICE` 后，`wl.status` 能回读 `pair_result` 和 `paired_device_name`。

## 11. 常见问题

### PairStart 返回 OK，但没有配对成功

这是预期语义。`PairStart` 是受理型命令，`OK` 只表示固件开始执行配对流程。最终结果必须读取 `GetStatusInfo.pair_result`，或使用 `wireless_pair_start_and_wait()`。

### SetPushFreq 返回 BAD_PARAM

当前固件仅接受 `2` 或 `4`。旧文档中出现过 `1/2/4` 的描述，以当前 SDK 和固件为准。

### SetPairResultInfo 返回 BUSY

设备正在配对中，`pairing_busy=1`。请等待配对终态后再写入结果。

### 等待配对结果超时

默认建议总超时为 `35s`，覆盖固件约 `30s` 的配对窗口。若仍超时，优先检查 `wl.status` 中的 `pair_step`、`link_state` 和 `in_config_mode`。

### 串口响应超时

检查端口是否正确、是否被其他程序占用、设备是否上电、线缆是否稳定。调试时可加 `--debug` 查看原始 QnTP 收发帧。
