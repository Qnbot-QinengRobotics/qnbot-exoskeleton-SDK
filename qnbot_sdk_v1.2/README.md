# Qnbot Python SDK Usage Guide

Revision: 2026-04-27

This document explains how to use the Qnbot Python SDK in the `qnbot_sdk_v1.2/` directory to communicate with devices. The SDK supports both QnTP request/response, legacy telemetry stream parsing, and Wireless pairing & configuration interfaces.

## 0. Device Type Support Matrix

| device_type | Device Name | QnTP Coverage Notes |
|------|------|------|
| `0x0101` | `Qnbot Exo Std` | Covers `System/DeviceProfile/Telemetry/Encoder/Handset/Imu/Haptics`, typically no Wireless(`0x84`) |
| `0x0102` | `Qnbot Exo Plus` | Similar coverage to `0x0101`, typically no Wireless(`0x84`) |
| `0x0103` | `Qnbot Exo Plus Wireless / RF` | Adds `Wireless(0x84)` plus `System.Status(0x03)` and `System.EnterDfu(0x80)` on top of std/plus |

QnTP differences across device types:

- All three device types support IMU output master switch messages: `Imu.SetOutputEnable(0x20)` and `Imu.GetOutputEnable(0x21)`.
- `0x0101` and `0x0102` share the same basic QnTP message set.
- `0x0103` is generally a superset, supporting Wireless pairing/config and system extension messages.

## 1. File Layout

| File | Purpose |
|------|--------|
| `qnbot_sdk.py` | Python SDK core library, provides serial connection, protocol framing/parsing, and high-level API. |
| `qnbot_cli.py` | CLI entry script. |
| `cli_utils.py` | CLI interaction logic and output formatting. |

It is recommended to use files directly from the `qnbot_sdk_v1.2/` directory for integration. For standalone SDK distribution, copy `qnbot_sdk.py`, `qnbot_cli.py`, `cli_utils.py`, and this document together.

## 2. Prerequisites

Requirements:

- Python 3.8+
- Serial dependency `pyserial`
- Windows uses `COMx` ports, Linux/macOS uses `/dev/ttyACM0`, `/dev/tty.usbmodemXXXX` etc.

Install dependency:

```bash
pip install pyserial
```

Run CLI from within the project directory:

```bash
cd qnbot_sdk_v1.2
python qnbot_cli.py --port COM5
```

Linux/macOS example:

```bash
cd qnbot_sdk_v1.2
python qnbot_cli.py --port /dev/ttyACM0
```

## 3. Quick Start

Minimal Python example:

```python
from qnbot_sdk import QnbotClient

with QnbotClient(port="COM5", baudrate=2_000_000) as client:
    ver = client.get_system_version()
    st = client.get_system_status()
    print(f"type=0x{ver.device_type:04X} battery={st.battery_mv}mV/{st.battery_percent}%")
```

Common initialization parameters:

| Parameter | Default | Description |
|------|--------|------|
| `port` | Required | Serial port path, e.g. `COM5` or `/dev/ttyACM0`. |
| `baudrate` | `2_000_000` | Serial baud rate. Not critical for USB CDC. |
| `protocol_mode` | `auto` | Parsing mode: `auto`, `legacy`, `qntp`. |
| `read_timeout` | `0.02` | Serial read timeout in seconds. |
| `dispatch_queue_size` | `2048` | Callback dispatch queue capacity. |

## 4. CLI Usage

Start interactive CLI:

```bash
python qnbot_cli.py --port COM5
```

Common startup options:

```bash
python qnbot_cli.py --port COM5 --debug
python qnbot_cli.py --port COM5 --telemetry-print
python qnbot_cli.py --port COM5 --protocol-mode qntp
python qnbot_cli.py --port COM5 --no-interactive --duration 10
```

Type `help` inside the CLI to see commands. Currently supported:

| Command | Description |
|------|------|
| `sys.version` | Get basic system version info (without status extension fields). |
| `sys.status` | Get extended system status (battery, wireless link, SN, device name). |
| `sys.caps` | Get capabilities bitmap. |
| `sys.dfu` | Request system DFU entry. |
| `telemetry on/off` | Toggle telemetry printing. |
| `telemetry mode line/stream` | Switch telemetry output mode. |
| `enc.list` | Get encoder list. |
| `enc.info <ch>` | Get single encoder info. |
| `enc.zero.get <ch>` | Get encoder zero position. |
| `enc.zero.set_here <ch>` | Set current position as zero. |
| `enc.zero.set <ch> <zero_value>` | Set encoder zero value. |
| `imu.list` | Get IMU list. |
| `imu.info <idx>` | Get single IMU info. |
| `imu.mag.start <idx>` | Start IMU magnetometer calibration. |
| `imu.mag.finish <idx>` | Finish IMU magnetometer calibration and save. |
| `imu.output.get` | Get global IMU runtime output master switch state. |
| `imu.output.set <0|1> [persist]` | Set global IMU output master switch, `persist` optional `0/1`, defaults to `1` (write to Flash). |
| `wl.status` | Get Wireless status. |
| `wl.pair.start [role]` | Start Wireless pairing, `role` can be `master`, `slave`, `direct`. |
| `wl.pair.wait [timeout_s]` | Wait for pairing flow to reach final state. |
| `wl.pair.run [role] [timeout_s]` | Start pairing and wait for final state. |
| `wl.pair.cancel` | Cancel Wireless pairing. |
| `wl.reset` | Reset Wireless module. |
| `wl.config.enter` | Enter Wireless config mode. |
| `wl.config.exit` | Exit Wireless config mode. |
| `wl.stream <enable>` | Set Wireless passthrough switch, `enable` can be `0` or `1`. |
| `wl.push <freq>` | Set Wireless push frequency option, `freq` can be `2` or `4`. |
| `wl.result <0..5> [peer_name]` | Write pairing result and peer device name. |
| `stats` | View parser statistics. |

Pairing CLI example:

```text
wl.status
wl.pair.run slave 35
wl.status
```

The return value of `wl.pair.start` only indicates the command was accepted. The final result must be checked via `wl.pair.wait` or `wl.status`. When `role` is omitted, the firmware default role is used.

## 5. Common Python API

### 5.1 System

```python
with QnbotClient(port="COM5") as client:
    version = client.get_system_version()
    status = client.get_system_status()
    caps = client.get_system_capabilities()
```

`SystemVersionInfo` main fields:

| Field | Description |
|------|------|
| `status_code` | Status code. |
| `proto_major/proto_minor` | Protocol version. |
| `device_type` | Device type. |
| `platform/revision/feature/build` | Firmware version fields. |

`SystemStatusInfo` main fields:

| Field | Description |
|------|------|
| `status_code` | Status code. |
| `battery_mv` | Battery voltage in mV. |
| `battery_percent` | Battery percentage, `0xFF` means charging or wired power. |
| `wireless_link_state` | Wireless link state, `0/1`. |
| `serial` | Device SN, raw bytes. |
| `device_name` | Device name. |

Enter DFU:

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

Notes:

- `channel_index` is the encoder channel number.
- `set_encoder_zero_here()` returns 4 bytes on current mainline firmware; legacy firmware may return additional `angle_raw`. The SDK is compatible with both.
- `zero_value` for `set_encoder_zero_value()` should stay within `0~16383`.

### 5.3 IMU

```python
with QnbotClient(port="COM5") as client:
    imu_list = client.get_imu_info_list()
    imu0 = client.get_imu_info(0)

    client.imu_mag_calibrate(0, 0x01)  # Start calibration
    # Slowly rotate device around X/Y/Z axes
    client.imu_mag_calibrate(0, 0x02)  # Finish and save

    client.set_imu_output_enable(0, persist=True)  # Disable all IMU output and persist
    state = client.get_imu_output_enable()         # Read global IMU output master switch state
```

`imu_mag_calibrate()` `action`:

| Value | Description |
|----|------|
| `0x01` | Start magnetometer calibration. |
| `0x02` | Finish magnetometer calibration and save. |

`set_imu_output_enable()` / `get_imu_output_enable()` returns `ImuOutputEnableResult`:

| Field | Description |
|------|------|
| `status_code` | Generic status code, `0x00` means success. |
| `enable` | Current RAM runtime master switch state, `0=off`, `1=on`. |
| `persisted` | Flash persistence state or persistence completion flag. |
| `capability_mask` | IMU compile-time capability bitmap, `bit0=IMU0`, `bit1=IMU1`. |
| `error_code` | `0=no error`, `1=Flash write failed`, `2=firmware has no IMU capability`. |

Notes:

- `persist=True` requests the firmware to write to Flash, persisting the global IMU output master switch across reboots.
- Disabling IMU is a "report-level switch"; it does not stop UART/WIT initialization or low-level reception.
- When disabled, the legacy real-time stream payload shortens to 48 bytes (base data); when enabled, IMU data length is restored based on compile-time capability; `imu.list` no longer lists IMU entries.

## 6. Wireless Pairing & Configuration

### 6.1 Status Fields

```python
st = client.get_wireless_status_info()
print(st.pairing_busy, st.pair_step, st.pair_result, st.paired_device_name)
```

`WirelessStatusInfo` main fields:

| Field | Description |
|------|------|
| `status_code` | Status code. |
| `pairing_busy` | Whether pairing flow is busy, `0/1`. |
| `pair_step` | Pairing state machine stage. |
| `pair_result` | Pairing result. |
| `in_config_mode` | Whether in config mode. |
| `link_state` | Wireless link pin state. |
| `passthrough_enabled` | Passthrough switch. |
| `push_freq_option` | Push frequency option. |
| `local_device_name` | Local device name. |
| `paired_device_name` | Paired device name. |

`pair_result` enumeration:

| Constant | Value | Description |
|------|----|------|
| `WIRELESS_PAIR_RESULT_NONE` | `0` | No result. |
| `WIRELESS_PAIR_RESULT_RUNNING` | `1` | Pairing in progress. |
| `WIRELESS_PAIR_RESULT_OK` | `2` | Pairing succeeded. |
| `WIRELESS_PAIR_RESULT_TIMEOUT` | `3` | Pairing timed out. |
| `WIRELESS_PAIR_RESULT_CANCELED` | `4` | Canceled. |
| `WIRELESS_PAIR_RESULT_ERROR` | `5` | Pairing error. |

`pair_step` enumeration:

| Constant | Value |
|------|----|
| `WIRELESS_PAIR_STEP_IDLE` | `0` |
| `WIRELESS_PAIR_STEP_PREPARE` | `1` |
| `WIRELESS_PAIR_STEP_SET_NAME` | `2` |
| `WIRELESS_PAIR_STEP_SET_ROLE` | `3` |
| `WIRELESS_PAIR_STEP_REPREPARE` | `4` |
| `WIRELESS_PAIR_STEP_SEND_CMD` | `5` |
| `WIRELESS_PAIR_STEP_WAIT_PEER` | `6` |
| `WIRELESS_PAIR_STEP_FINISHING` | `7` |

### 6.2 Recommended Pairing Flow

The simplest approach is to start and wait for the final state:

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

Role modes:

| Constant | Value | Description |
|------|----|------|
| `WIRELESS_ROLE_MASTER` | `0` | Master mode. |
| `WIRELESS_ROLE_SLAVE` | `1` | Slave mode. |
| `WIRELESS_ROLE_DIRECT_PAIR` | `2` | Direct pairing, skips set-name and set-role steps. |

Step-by-step flow:

```python
from qnbot_sdk import QnbotClient, WIRELESS_ROLE_MASTER

with QnbotClient(port="COM5") as client:
    ack = client.wireless_pair_start(role_mode=WIRELESS_ROLE_MASTER)
    print(f"PairStart status=0x{ack.status_code:02X}")

    final = client.wait_wireless_pair_result(timeout=35.0, poll_interval=0.3)
    print(final.pair_result, final.paired_device_name)
```

Note: `wireless_pair_start()` returning `OK` only means the firmware accepted the pairing command, not that pairing succeeded. The final result is determined by `wait_wireless_pair_result()` or `get_wireless_status_info().pair_result`.

### 6.3 Cancel Pairing

```python
ack = client.wireless_pair_cancel()
print(f"PairCancel status=0x{ack.status_code:02X}")

final = client.wait_wireless_pair_result(timeout=5.0, poll_interval=0.2)
print(final.pair_result)
```

### 6.4 Config Mode and Module Reset

```python
client.wireless_enter_config()
st = client.get_wireless_status_info()
print(st.in_config_mode)

client.wireless_exit_config()
client.wireless_reset()
```

Calling `Reset/EnterConfig/ExitConfig` while pairing is in progress may cause the firmware to return `STATUS_BUSY`.

### 6.5 Passthrough and Push Frequency

```python
client.wireless_set_stream_config(1)  # 1=enable passthrough, 0=disable passthrough
client.wireless_set_push_freq(4)      # Only supports 2 or 4
```

Notes:

- `wireless_set_stream_config()` only accepts `0/1`.
- `wireless_set_push_freq()` current firmware only accepts `2/4`, corresponding to approximately `2ms/4ms`.
- Push frequency setting is written to Flash and persists across reboots.

### 6.6 Write Pairing Result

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

Notes:

- The SDK sends in standard format: `pair_result(1B) + reserved(3B) + paired_device_name(32B)`.
- `pair_result` only accepts `0~5`.
- `paired_device_name` is truncated if over 32 bytes, zero-padded if under 32 bytes.
- When `pairing_busy=1`, the firmware returns `STATUS_BUSY` to avoid overwriting an ongoing pairing flow.

## 7. Telemetry Reading

Read real-time telemetry via callbacks:

```python
from qnbot_sdk import QnbotClient, TelemetrySnapshot

def on_telemetry(snap: TelemetrySnapshot) -> None:
    print(snap.arm_joint_left_rad, snap.arm_joint_right_rad)

with QnbotClient(port="COM5") as client:
    client.register_telemetry_callback(on_telemetry)
    input("Press Enter to stop...")
```

`TelemetrySnapshot` common fields:

| Field | Description |
|------|------|
| `joystick_left/right` | Left/right handset raw 4-tuple: `[axis_x, axis_y, key_mask, trigger]`. |
| `arm_joint_left/right` | Left/right arm encoder raw values. |
| `arm_joint_left_rad/right_rad` | Left/right arm joint values in radians. |
| `torso_acc/gyro/quat` | Torso IMU data. |
| `extra_acc/gyro/quat` | Extra IMU data. |
| `format_version` | Legacy data format version. |

Handset field structure:

| Index | Field | Description |
|------|------|------|
| `0` | `axis_x` | Joystick X-axis raw value. |
| `1` | `axis_y` | Joystick Y-axis raw value. |
| `2` | `key_mask` | Button/toggle switch bitmap. |
| `3` | `trigger` | Trigger value. |

`key_mask` parsing rules:

- Basic keys `B0~B4`: `bit0~bit4`, `0=pressed`, `1=released` (active-low).
- Toggle switch: `bit5`, `1=ON`, `0=OFF`.
- `0x0102 / 0x0103` extended keys: `bit8~bit12` correspond to `X0~X4`, also active-low.
- `bit6~bit7` and `bit13~bit15` are currently reserved.

The CLI displays the above fields as:

```text
Left Joystick: [raw=[1933, 2041, 7999, 4623]] axis=(1933,2041) keys=0x1F3F(-) toggle=ON trigger=4623
```

## 8. Raw QnTP Frames

For protocol debugging, register QnTP callbacks:

```python
from qnbot_sdk import QnbotClient, QnTPFrame

def on_qntp(frame: QnTPFrame) -> None:
    print(frame.msg_type, frame.msg_class, frame.msg_id, frame.seq, frame.payload.hex())

with QnbotClient(port="COM5") as client:
    client.register_qntp_callback(on_qntp)
    client.get_system_version()
```

You can also build frames directly:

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

## 9. Status Codes

| Constant | Value | Description |
|------|----|------|
| `STATUS_OK` | `0x00` | Success. |
| `STATUS_BAD_PARAM` | `0x01` | Invalid parameter. |
| `STATUS_BUSY` | `0x02` | Device busy. |
| `STATUS_NOT_READY` | `0x03` | Subsystem not ready. |
| `STATUS_UNSUPPORTED` | `0x04` | Feature not supported. |

## 10. Integration Checklist

Recommended verification sequence for host-side integration:

1. `sys.version` returns basic version fields; `sys.status` returns battery, SN, device name, and wireless link state.
2. `sys.caps` capability bitmap includes `System/Telemetry/Encoder/IMU/Wireless`.
3. `enc.list` returns encoder list; `enc.zero.get` reads zero position.
4. `imu.list` returns IMU status; `imu.mag.start/finish` respond normally.
5. `imu.output.get` returns global IMU output state; `imu.output.set 0 0` temporarily disables all IMU output.
6. `wl.status` returns local name, pairing result, and push frequency.
7. `wl.pair.run slave 35` or `wl.pair.run master 35` reaches final state.
8. `wl.push 2` and `wl.push 4` return `OK`; `wl.status` reads back the persisted value after reboot.
9. After `wl.result 2 PEER_DEVICE`, `wl.status` reflects `pair_result` and `paired_device_name`.

## 11. FAQ

### PairStart returns OK but pairing did not succeed

This is expected behavior. `PairStart` is an acceptance command; `OK` only means the firmware started the pairing flow. The final result must be read from `GetStatusInfo.pair_result`, or use `wireless_pair_start_and_wait()`.

### SetPushFreq returns BAD_PARAM

Current firmware only accepts `2` or `4`. Older documentation mentioned `1/2/4`; the current SDK and firmware are authoritative.

### SetPairResultInfo returns BUSY

The device is in an active pairing flow (`pairing_busy=1`). Wait for the pairing to reach a final state before writing the result.

### Pairing result wait timeout

The default total timeout is `35s`, covering the firmware's approximately `30s` pairing window. If timeout persists, check `wl.status` for `pair_step`, `link_state`, and `in_config_mode`.

### Serial response timeout

Check that the port is correct, not occupied by another program, the device is powered on, and the cable is stable. Use `--debug` to view raw QnTP send/receive frames.
