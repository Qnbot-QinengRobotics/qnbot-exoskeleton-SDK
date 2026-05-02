#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Qnbot SDK CLI tool (interactive and visualization).

Revision: V1.2
Date: 20260306
Author: Hangzhou Qineng Robot Co., Ltd

Qnbot SDK usage example.
"""

from __future__ import annotations

from typing import Dict, List, Optional
import os
import select
import sys
import threading
import time

from qnbot_sdk import (
    BATTERY_PERCENT_CHARGING,
    QnbotClient,
    QnTPFrame,
    TelemetrySnapshot,
    SystemCapabilities,
    SystemStatusInfo,
    SystemVersionInfo,
    EncoderInfo,
    EncoderInfoList,
    EncoderZeroValue,
    EncoderSetZeroHereResult,
    EncoderSetZeroValueResult,
    ImuInfo,
    ImuInfoList,
    ImuMagCalibrateResult,
    ImuOutputEnableResult,
    WirelessCommandResult,
    WirelessPairWaitResult,
    WirelessStatusInfo,
    WIRELESS_PAIR_RESULT_CANCELED,
    WIRELESS_PAIR_RESULT_ERROR,
    WIRELESS_PAIR_RESULT_NONE,
    WIRELESS_PAIR_RESULT_OK,
    WIRELESS_PAIR_RESULT_RUNNING,
    WIRELESS_PAIR_RESULT_TIMEOUT,
    WIRELESS_ROLE_DIRECT_PAIR,
    WIRELESS_ROLE_MASTER,
    WIRELESS_ROLE_SLAVE,
    MSGCLASS_IMU,
    MSGCLASS_WIRELESS,
)


# -----------------------------
# CLI utility functions
# -----------------------------

DEVICE_TYPE_EXO_STD = 0x0101
DEVICE_TYPE_EXO_PLUS = 0x0102
DEVICE_TYPE_EXO_PLUS_WIRELESS = 0x0103

_DEVICE_TYPE_NAME = {
    DEVICE_TYPE_EXO_STD: "Qnbot Exo Std",
    DEVICE_TYPE_EXO_PLUS: "Qnbot Exo Plus",
    DEVICE_TYPE_EXO_PLUS_WIRELESS: "Qnbot Exo Plus Wireless / RF",
}


def _strip_placeholder(value: str) -> str:
    text = value.strip()
    if len(text) >= 2 and ((text[0] == "[" and text[-1] == "]") or
                           (text[0] == "<" and text[-1] == ">")):
        text = text[1:-1].strip()
    return text


def _parse_int(value: str) -> int:
    """Support decimal and 0x-prefixed hex"""
    return int(_strip_placeholder(value), 0)


def _caps_has_class(caps: Optional[SystemCapabilities], msg_class: int) -> bool:
    if caps is None:
        return False
    if caps.status_code != 0x00:
        return False
    if len(caps.supported_class) < 32:
        return False
    byte_idx = msg_class >> 3
    bit_idx = msg_class & 0x07
    if byte_idx >= len(caps.supported_class):
        return False
    return ((caps.supported_class[byte_idx] >> bit_idx) & 0x01) == 1


def _build_runtime_support(
    device_type: Optional[int],
    caps: Optional[SystemCapabilities],
) -> Dict[str, bool]:
    support = {
        "imu_output": True,
        "wireless": True,
    }
    if device_type is None:
        return support
    # IMU output master switch enabled by capability bitmap (std/plus/rf may support, ultimately depends on firmware).
    support["imu_output"] = _caps_has_class(caps, MSGCLASS_IMU)
    # Wireless command domain checked against capability bitmap; hidden if not set.
    support["wireless"] = _caps_has_class(caps, MSGCLASS_WIRELESS)
    return support


def _print_help(runtime_support: Optional[Dict[str, bool]] = None) -> None:
    def _enabled(key: str) -> bool:
        if runtime_support is None:
            return True
        return runtime_support.get(key, True)

    print("Available commands:")
    print("  help                               Show help")
    print("  q                                  Quick exit (no Enter needed)")
    print("  exit | quit                        Exit")
    print("  sys.version                        Get system version")
    print("  sys.status                         Get system status (battery/wireless/SN/name)")
    print("  sys.caps                           Get system capabilities bitmap")
    print("  sys.dfu                            Request system DFU entry")
    print("  telemetry on|off                   Toggle telemetry printing")
    print("  telemetry mode line|stream         Telemetry output mode (line refresh/continuous)")
    print("  enc.list                           Get encoder list")
    print("  enc.info <ch>                      Get single encoder info")
    print("  enc.zero.get <ch>                  Get encoder zero value")
    print("  enc.zero.set_here <ch>             Set current position as zero")
    print("  enc.zero.set <ch> <zero_value>     Set encoder zero value")
    print("  imu.list                           Get IMU list")
    print("  imu.info <idx>                     Get single IMU info")
    print("  imu.mag.start <idx>                Start IMU magnetometer calibration")
    print("  imu.mag.finish <idx>               Finish IMU magnetometer calibration")
    if _enabled("imu_output"):
        print("  imu.output.get                     Get global IMU output master switch state")
        print("  imu.output.set <0|1> [persist]     Set global IMU output master switch, persist=0/1, default 1")
    if _enabled("wireless"):
        print("  wl.status                          Get Wireless status")
        print("  wl.pair.start [role]               Start Wireless pairing, role=master/slave/direct")
        print("  wl.pair.wait [timeout_s]           Wait for pairing final state")
        print("  wl.pair.run [role] [timeout_s]     Start pairing and wait for final state")
        print("  wl.pair.cancel                     Cancel Wireless pairing")
        print("  wl.reset                           Reset Wireless module")
        print("  wl.config.enter                    Enter Wireless config mode")
        print("  wl.config.exit                     Exit Wireless config mode")
        print("  wl.stream <enable>                 Set Wireless passthrough switch, enable=0/1")
        print("  wl.push <freq>                     Set Wireless push frequency, freq=2/4")
        print("  wl.result <0..5> [peer_name]       Write pairing result and peer device name")
    print("  stats                              Show parser statistics")
    if runtime_support is not None and not _enabled("imu_output"):
        print("Note: The current device does not expose IMU output master switch commands (imu.output.*).")
    if runtime_support is not None and not _enabled("wireless"):
        print("Note: The current device does not expose Wireless command domain (wl.*).")
    if _enabled("wireless"):
        print("Example: wl.pair.start slave | wl.stream 1 | wl.push 4 (do not type the []/<> brackets)")
    else:
        print("Example: enc.list | imu.list | stats (do not type the []/<> brackets)")


def _print_system_info(info: SystemVersionInfo) -> None:
    print(
        "System Version(System.GetVersion):",
        f"status=0x{info.status_code:02X}",
        f"proto={info.proto_major}.{info.proto_minor}",
        f"device=0x{info.device_type:04X}",
        f"platform={info.platform}",
        f"revision={info.revision}",
        f"feature={info.feature}",
        f"build={info.build}",
    )


def _print_system_status(info: SystemStatusInfo) -> None:
    serial_text = info.serial.decode("ascii", errors="ignore") if info.serial else "-"
    device_name_text = info.device_name if info.device_name else "-"
    if info.battery_percent == BATTERY_PERCENT_CHARGING:
        battery_text = f"{info.battery_mv}mV/Charging"
    else:
        battery_text = f"{info.battery_mv}mV/{info.battery_percent}%"
    print(
        "System Status(System.Status):",
        f"status=0x{info.status_code:02X}",
        f"battery={battery_text}",
        f"wireless={'Connected' if info.wireless_link_state else 'Disconnected'}",
        f"SN={serial_text}",
        f"Name={device_name_text}",
    )


def _print_caps(caps: SystemCapabilities) -> None:
    print(f"System Capabilities(System.GetCapabilities): status=0x{caps.status_code:02X}")
    print(f"Bitmap(32B)={caps.supported_class.hex()}")


def _print_encoder_info(info: EncoderInfo) -> None:
    if info.status_code != 0x00:
        print(f"Encoder info: status=0x{info.status_code:02X} (device may not support)")
        return
    print(
        f"Encoder info: status=0x{info.status_code:02X} "
        f"ch={info.channel_index} id={info.encoder_id} "
        f"hw=0x{info.hw_version:04X} fw=0x{info.fw_version:04X} "
        f"serial={info.serial.hex()}"
    )


def _print_encoder_list(info_list: EncoderInfoList) -> None:
    if info_list.status_code != 0x00:
        print(f"Encoder list: status=0x{info_list.status_code:02X} (device may not support)")
        return
    print(f"Encoder list: status=0x{info_list.status_code:02X} count={len(info_list.entries)}")
    for e in info_list.entries:
        print(
            f"  ch={e.channel_index} id={e.encoder_id} "
            f"hw=0x{e.hw_version:04X} fw=0x{e.fw_version:04X} "
            f"serial={e.serial.hex()}"
        )


def _print_imu_info(info: ImuInfo) -> None:
    if info.status_code != 0x00:
        print(f"IMU info: status=0x{info.status_code:02X} (device may not support)")
        return
    print(
        f"IMU info: status=0x{info.status_code:02X} "
        f"idx={info.imu_index} version=0x{info.version:08X}"
    )


def _print_imu_list(info_list: ImuInfoList) -> None:
    if info_list.status_code != 0x00:
        print(f"IMU list: status=0x{info_list.status_code:02X} (device may not support)")
        return
    print(f"IMU list: status=0x{info_list.status_code:02X} count={len(info_list.entries)}")
    for e in info_list.entries:
        print(f"  idx={e.imu_index} version=0x{e.version:08X}")


def _print_imu_output_enable(label: str, result: ImuOutputEnableResult) -> None:
    print(
        f"{label}: status=0x{result.status_code:02X}({_status_text(result.status_code)}) "
        f"enable={result.enable} persisted={result.persisted} "
        f"capability_mask=0x{result.capability_mask:02X} "
        f"err={result.error_code}"
    )


def _pair_result_text(value: int) -> str:
    mapping = {
        WIRELESS_PAIR_RESULT_NONE: "NONE",
        WIRELESS_PAIR_RESULT_RUNNING: "RUNNING",
        WIRELESS_PAIR_RESULT_OK: "OK",
        WIRELESS_PAIR_RESULT_TIMEOUT: "TIMEOUT",
        WIRELESS_PAIR_RESULT_CANCELED: "CANCELED",
        WIRELESS_PAIR_RESULT_ERROR: "ERROR",
    }
    return mapping.get(value, f"UNKNOWN({value})")


def _pair_role_value(value: str) -> int:
    role = _strip_placeholder(value).lower()
    mapping = {
        "master": WIRELESS_ROLE_MASTER,
        "m": WIRELESS_ROLE_MASTER,
        "slave": WIRELESS_ROLE_SLAVE,
        "s": WIRELESS_ROLE_SLAVE,
        "direct": WIRELESS_ROLE_DIRECT_PAIR,
        "d": WIRELESS_ROLE_DIRECT_PAIR,
        "directpair": WIRELESS_ROLE_DIRECT_PAIR,
    }
    if role not in mapping:
        raise ValueError("role only supports master/slave/direct")
    return mapping[role]


def _status_text(value: int) -> str:
    mapping = {
        0x00: "OK",
        0x01: "BAD_PARAM",
        0x02: "BUSY",
        0x03: "NOT_READY",
        0x04: "UNSUPPORTED",
    }
    return mapping.get(value, f"UNKNOWN({value})")


def _decode_button_mask(mask_value: int) -> str:
    """
    Parse handset button bitmask into human-readable text.

    The third field is treated as a uint16 bitmask, displayed as hex
    with a list of pressed buttons.

    Convention: buttons are active-low, i.e. bit=0 means pressed.
    Default shows five basic keys B0~B4; plus/rf variants can
    additionally enable extended key parsing.
    """
    return _decode_button_mask_with_profile(mask_value, extended_keys=False)


def _decode_button_mask_with_profile(mask_value: int, extended_keys: bool = False) -> str:
    """
    Parse bitmask according to device button profile:
    - Basic keys: bit0~bit4 -> B0~B4 (active-low)
    - Extended keys (plus/rf): bit8~bit12 -> X0~X4 (active-low)
    """
    mask = mask_value & 0xFFFF
    pressed = [f"B{bit}" for bit in range(5) if ((mask >> bit) & 0x01) == 0]
    if extended_keys:
        pressed.extend([f"X{bit}" for bit in range(5) if ((mask >> (8 + bit)) & 0x01) == 0])
    if not pressed:
        return f"0x{mask:04X}(-)"
    return f"0x{mask:04X}({','.join(pressed)})"


def _decode_toggle_switch(mask_value: int) -> str:
    """
    Parse handset toggle switch (bit5).
    Convention: bit5=1 means toggle is ON/set, bit5=0 means released.
    """
    mask = mask_value & 0xFFFF
    is_on = ((mask >> 5) & 0x01) == 1
    return "ON" if is_on else "OFF"


def _format_joystick(label: str, values: List[int], extended_keys: bool = False) -> str:
    """
    Handset field visualization:
    [axis0, axis1, key_mask, axis3] -> axis values + button bitmask
    """
    if len(values) < 4:
        return f"{label}{values}"
    mask = values[2]
    key_desc = _decode_button_mask_with_profile(mask, extended_keys=extended_keys)
    toggle_desc = _decode_toggle_switch(mask)
    return (
        f"{label}[raw={values}] "
        f"axis=({values[0]},{values[1]}) "
        f"keys={key_desc} "
        f"toggle={toggle_desc} "
        f"trigger={values[3]}"
    )


def _print_wireless_status(info: WirelessStatusInfo) -> None:
    print(
        "Wireless Status:",
        f"status=0x{info.status_code:02X}",
        f"busy={info.pairing_busy}",
        f"step={info.pair_step}",
        f"result={_pair_result_text(info.pair_result)}",
        f"in_config={info.in_config_mode}",
        f"link={info.link_state}",
        f"passthrough={info.passthrough_enabled}",
        f"push={info.push_freq_option}",
        f"local={info.local_device_name or '-'}",
        f"peer={info.paired_device_name or '-'}",
    )


def _print_wireless_command_result(label: str, result: WirelessCommandResult) -> None:
    print(f"{label}: status=0x{result.status_code:02X}({_status_text(result.status_code)})")


def _print_wireless_pair_wait_result(result: WirelessPairWaitResult) -> None:
    print(
        f"Pair flow: accept=0x{result.accepted_status:02X} "
        f"elapsed={result.elapsed_s:.2f}s"
    )
    _print_wireless_status(result.final_status)


class _TerminalCbreak:
    """CLI-specific: switch terminal to cbreak mode for keypress without Enter."""

    def __init__(self) -> None:
        self._enabled = False
        self._fd = None
        self._old = None

    def __enter__(self):
        if os.name != "nt":
            import termios
            import tty

            self._fd = sys.stdin.fileno()
            self._old = termios.tcgetattr(self._fd)
            tty.setcbreak(self._fd)
            self._enabled = True
        return self

    def __exit__(self, exc_type, exc, tb):
        if self._enabled and self._fd is not None and self._old is not None:
            import termios

            termios.tcsetattr(self._fd, termios.TCSADRAIN, self._old)
        self._enabled = False


def _read_key_nonblock() -> Optional[str]:
    """CLI-specific: non-blocking read single char, returns None if no input."""
    if os.name == "nt":
        import msvcrt

        if msvcrt.kbhit():
            ch = msvcrt.getwch()
            return ch
        return None
    r, _, _ = select.select([sys.stdin], [], [], 0.0)
    if not r:
        return None
    return sys.stdin.read(1)


def _read_command(exit_event: threading.Event, input_state: Dict[str, str]) -> Optional[str]:
    """CLI-specific: custom line input, press q to exit directly."""
    buf: List[str] = []
    prompt = "qnbot> "
    input_state["buf"] = ""
    input_state["prompt_active"] = True
    sys.stdout.write(prompt)
    sys.stdout.flush()
    while not exit_event.is_set():
        ch = _read_key_nonblock()
        if ch is None:
            time.sleep(0.02)
            continue
        if ch in ("\n", "\r"):
            sys.stdout.write("\n")
            sys.stdout.flush()
            line = "".join(buf).strip()
            input_state["buf"] = ""
            input_state["prompt_active"] = False
            return line
        if ch in ("\x03",):  # Ctrl+C
            exit_event.set()
            input_state["prompt_active"] = False
            return None
        if ch.lower() == "q":
            exit_event.set()
            input_state["prompt_active"] = False
            return None
        if ch in ("\x7f", "\b"):  # Backspace
            if buf:
                buf.pop()
                sys.stdout.write("\b \b")
                sys.stdout.flush()
                input_state["buf"] = "".join(buf)
            continue
        # Printable characters
        if " " <= ch <= "~":
            buf.append(ch)
            sys.stdout.write(ch)
            sys.stdout.flush()
            input_state["buf"] = "".join(buf)
    return None


# -----------------------------
# CLI main loop
# -----------------------------


def _run_interactive(
    client: QnbotClient,
    telemetry_print: List[bool],
    telemetry_style: List[str],
    debug_enabled: bool,
    exit_event: threading.Event,
    input_state: Dict[str, str],
    runtime_support: Optional[Dict[str, bool]] = None,
) -> None:
    _print_help(runtime_support)
    while not exit_event.is_set():
        line = _read_command(exit_event, input_state)
        if exit_event.is_set():
            break
        if not line:
            continue
        cmd = line.lower()
        parts = line.split()

        if cmd in ("help", "?"):
            _print_help(runtime_support)
            continue
        if cmd in ("exit", "quit"):
            exit_event.set()
            break

        try:
            if cmd == "sys.version":
                _print_system_info(client.get_system_version())
            elif cmd == "sys.status":
                _print_system_status(client.get_system_status())
            elif cmd == "sys.caps":
                _print_caps(client.get_system_capabilities())
            elif cmd == "sys.dfu":
                status = client.enter_system_dfu()
                print(f"System.EnterDfu: status=0x{status:02X}")
            elif parts[0].lower() == "telemetry":
                if len(parts) == 3 and parts[1].lower() == "mode":
                    mode = parts[2].lower()
                    if mode not in ("line", "stream"):
                        print("Usage: telemetry mode line|stream")
                        continue
                    telemetry_style[0] = mode
                    print(f"Telemetry output mode switched to: {telemetry_style[0]}")
                    continue
                if len(parts) != 2 or parts[1].lower() not in ("on", "off"):
                    print("Usage: telemetry on|off")
                    print("Or  : telemetry mode line|stream")
                    continue
                sub = parts[1].lower()
                telemetry_print[0] = sub == "on"
                print(f"Telemetry printing {'enabled' if telemetry_print[0] else 'disabled'}")
                if telemetry_print[0]:
                    print("Hint: press q to exit directly (no Enter needed)")
            elif parts[0].lower() == "enc.list":
                _print_encoder_list(client.get_encoder_info_list())
            elif parts[0].lower() == "enc.info":
                if len(parts) != 2:
                    print("Usage: enc.info <ch>")
                    continue
                _print_encoder_info(client.get_encoder_info(_parse_int(parts[1])))
            elif parts[0].lower() == "enc.zero.get":
                if len(parts) != 2:
                    print("Usage: enc.zero.get <ch>")
                    continue
                res: EncoderZeroValue = client.get_encoder_zero_value(_parse_int(parts[1]))
                print(
                    f"Encoder zero: status=0x{res.status_code:02X} "
                    f"ch={res.channel_index} zero={res.zero_value}"
                )
            elif parts[0].lower() == "enc.zero.set_here":
                if len(parts) != 2:
                    print("Usage: enc.zero.set_here <ch>")
                    continue
                res: EncoderSetZeroHereResult = client.set_encoder_zero_here(_parse_int(parts[1]))
                if res.angle_raw is None:
                    print(
                        f"Set zero: status=0x{res.status_code:02X} "
                        f"ch={res.channel_index} zero={res.zero_offset}"
                    )
                else:
                    print(
                        f"Set zero: status=0x{res.status_code:02X} "
                        f"ch={res.channel_index} zero={res.zero_offset} angle={res.angle_raw}"
                    )
            elif parts[0].lower() == "enc.zero.set":
                if len(parts) != 3:
                    print("Usage: enc.zero.set <ch> <zero_value>")
                    continue
                res: EncoderSetZeroValueResult = client.set_encoder_zero_value(
                    _parse_int(parts[1]), _parse_int(parts[2])
                )
                print(
                    f"Set zero value: status=0x{res.status_code:02X} ch={res.channel_index}"
                )
            elif parts[0].lower() == "imu.list":
                _print_imu_list(client.get_imu_info_list())
            elif parts[0].lower() == "imu.info":
                if len(parts) != 2:
                    print("Usage: imu.info <idx>")
                    continue
                _print_imu_info(client.get_imu_info(_parse_int(parts[1])))
            elif parts[0].lower() == "imu.mag.start":
                if len(parts) != 2:
                    print("Usage: imu.mag.start <idx>")
                    continue
                res: ImuMagCalibrateResult = client.imu_mag_calibrate(_parse_int(parts[1]), 0x01)
                print(
                    f"Start calibration: status=0x{res.status_code:02X} "
                    f"idx={res.imu_index} state={res.state} err=0x{res.error_code:04X}"
                )
                print("Operation: slowly rotate the device around X/Y/Z axes to collect magnetic field data in all orientations, then finish calibration to save automatically.")
            elif parts[0].lower() == "imu.mag.finish":
                if len(parts) != 2:
                    print("Usage: imu.mag.finish <idx>")
                    continue
                res: ImuMagCalibrateResult = client.imu_mag_calibrate(_parse_int(parts[1]), 0x02)
                print(
                    f"Finish calibration: status=0x{res.status_code:02X} "
                    f"idx={res.imu_index} state={res.state} err=0x{res.error_code:04X}"
                )
                print("Operation: calibration finished and data saved.")
            elif parts[0].lower() == "imu.output.get":
                if runtime_support is not None and not runtime_support.get("imu_output", True):
                    print("This device does not support imu.output commands (use help to see available commands).")
                    continue
                if len(parts) != 1:
                    print("Usage: imu.output.get")
                    continue
                res = client.get_imu_output_enable()
                _print_imu_output_enable("IMU output switch", res)
            elif parts[0].lower() == "imu.output.set":
                if runtime_support is not None and not runtime_support.get("imu_output", True):
                    print("This device does not support imu.output commands (use help to see available commands).")
                    continue
                if len(parts) not in (2, 3):
                    print("Usage: imu.output.set <0|1> [persist], persist defaults to 1")
                    continue
                persist = _parse_int(parts[2]) if len(parts) == 3 else 1
                res = client.set_imu_output_enable(
                    _parse_int(parts[1]),
                    persist,
                )
                _print_imu_output_enable("IMU set output switch", res)
            elif parts[0].lower() == "wl.status":
                if runtime_support is not None and not runtime_support.get("wireless", True):
                    print("This device does not support wl commands (use help to see available commands).")
                    continue
                _print_wireless_status(client.get_wireless_status_info())
            elif parts[0].lower() == "wl.pair.start":
                if runtime_support is not None and not runtime_support.get("wireless", True):
                    print("This device does not support wl commands (use help to see available commands).")
                    continue
                role_mode = None
                if len(parts) >= 2:
                    role_mode = _pair_role_value(parts[1])
                res = client.wireless_pair_start(role_mode=role_mode)
                _print_wireless_command_result("Wireless.PairStart", res)
                print("Note: this response only confirms command acceptance. Check final result via wl.status or wl.pair.wait.")
            elif parts[0].lower() == "wl.pair.wait":
                if runtime_support is not None and not runtime_support.get("wireless", True):
                    print("This device does not support wl commands (use help to see available commands).")
                    continue
                timeout_s = float(parts[1]) if len(parts) >= 2 else 35.0
                status = client.wait_wireless_pair_result(timeout=timeout_s)
                _print_wireless_status(status)
            elif parts[0].lower() == "wl.pair.run":
                if runtime_support is not None and not runtime_support.get("wireless", True):
                    print("This device does not support wl commands (use help to see available commands).")
                    continue
                role_mode = None
                timeout_s = 35.0
                if len(parts) >= 2:
                    try:
                        timeout_s = float(parts[1])
                    except ValueError:
                        role_mode = _pair_role_value(parts[1])
                if len(parts) >= 3:
                    timeout_s = float(parts[2])
                res = client.wireless_pair_start_and_wait(
                    role_mode=role_mode,
                    timeout=timeout_s,
                )
                _print_wireless_pair_wait_result(res)
            elif parts[0].lower() == "wl.pair.cancel":
                if runtime_support is not None and not runtime_support.get("wireless", True):
                    print("This device does not support wl commands (use help to see available commands).")
                    continue
                res = client.wireless_pair_cancel()
                _print_wireless_command_result("Wireless.PairCancel", res)
            elif parts[0].lower() == "wl.reset":
                if runtime_support is not None and not runtime_support.get("wireless", True):
                    print("This device does not support wl commands (use help to see available commands).")
                    continue
                res = client.wireless_reset()
                _print_wireless_command_result("Wireless.Reset", res)
            elif parts[0].lower() == "wl.config.enter":
                if runtime_support is not None and not runtime_support.get("wireless", True):
                    print("This device does not support wl commands (use help to see available commands).")
                    continue
                res = client.wireless_enter_config()
                _print_wireless_command_result("Wireless.EnterConfig", res)
            elif parts[0].lower() == "wl.config.exit":
                if runtime_support is not None and not runtime_support.get("wireless", True):
                    print("This device does not support wl commands (use help to see available commands).")
                    continue
                res = client.wireless_exit_config()
                _print_wireless_command_result("Wireless.ExitConfig", res)
            elif parts[0].lower() == "wl.stream":
                if runtime_support is not None and not runtime_support.get("wireless", True):
                    print("This device does not support wl commands (use help to see available commands).")
                    continue
                if len(parts) != 2:
                    print("Usage: wl.stream <enable>, enable=0/1")
                    continue
                res = client.wireless_set_stream_config(_parse_int(parts[1]))
                _print_wireless_command_result("Wireless.SetStreamConfig", res)
            elif parts[0].lower() == "wl.push":
                if runtime_support is not None and not runtime_support.get("wireless", True):
                    print("This device does not support wl commands (use help to see available commands).")
                    continue
                if len(parts) != 2:
                    print("Usage: wl.push <freq>, freq=2/4")
                    continue
                res = client.wireless_set_push_freq(_parse_int(parts[1]))
                _print_wireless_command_result("Wireless.SetPushFreq", res)
            elif parts[0].lower() == "wl.result":
                if runtime_support is not None and not runtime_support.get("wireless", True):
                    print("This device does not support wl commands (use help to see available commands).")
                    continue
                if len(parts) < 2:
                    print("Usage: wl.result <0..5> [peer_name]")
                    continue
                pair_result = _parse_int(parts[1])
                peer_name = "" if len(parts) < 3 else " ".join(parts[2:])
                res = client.wireless_set_pair_result_info(pair_result, peer_name)
                _print_wireless_command_result("Wireless.SetPairResultInfo", res)
            elif parts[0].lower() == "stats":
                print(client.get_stats())
            else:
                print("Unknown command. Type help to see available commands.")
        except Exception as e:
            print(f"Command failed: {e}")
            if debug_enabled:
                print("Debug hint: --debug is enabled, raw QnTP frame output is visible.")


def cli_main() -> int:
    import argparse

    parser = argparse.ArgumentParser(description="Qnbot SDK CLI (interactive test)")
    parser.add_argument("--port", required=True, help="Serial port path, e.g. /dev/tty.usbmodemXXXX")
    parser.add_argument("--baudrate", type=int, default=2_000_000, help="Baud rate (largely ignored for USB CDC)")
    parser.add_argument(
        "--duration",
        type=float,
        default=0.0,
        help="Telemetry reading duration in non-interactive mode (seconds), 0 means run until q pressed",
    )
    parser.add_argument(
        "--no-interactive",
        action="store_true",
        help="Disable interactive mode, just read telemetry for given duration",
    )
    parser.add_argument(
        "--debug",
        action="store_true",
        help="Enable CLI debug output (print raw QnTP frames)",
    )
    parser.add_argument(
        "--telemetry-style",
        choices=["line", "stream"],
        default="line",
        help="Telemetry output mode: line (refresh) or stream (continuous)",
    )
    parser.add_argument(
        "--protocol-mode",
        choices=["auto", "legacy", "qntp"],
        default=None,
        help="Parsing mode (default auto)",
    )
    parser.add_argument(
        "--dispatch-queue-size",
        type=int,
        default=2048,
        help="Callback dispatch queue capacity (prevents callback blocking on rx thread)",
    )
    parser.add_argument(
        "--telemetry-print",
        action="store_true",
        help="Start with telemetry printing on in interactive mode (default off)",
    )
    parser.add_argument(
        "--no-telemetry-print",
        action="store_true",
        help="Disable telemetry printing (can be toggled with telemetry on|off in interactive mode)",
    )
    args = parser.parse_args()

    if args.no_interactive:
        telemetry_print = [not args.no_telemetry_print]
    else:
        telemetry_print = [args.telemetry_print and (not args.no_telemetry_print)]
    telemetry_style = [args.telemetry_style]
    telemetry_state = {
        "last_rx_time": None,
        "freq_hz": 0.0,
        "window_start": None,
        "window_count": 0,
        "last_render": 0.0,
        "render_interval": 0.1,  # Line refresh throttle, prevents heavy printing from blocking decode
        "freq_window": 1.0,      # Frequency stats window (seconds)
        "latest_snap": None,
    }
    telemetry_lock = threading.Lock()
    stats_provider = {"fn": None}
    exit_event = threading.Event()
    input_state = {"buf": "", "prompt_active": False}
    debug_enabled = args.debug
    protocol_mode = args.protocol_mode or "auto"
    joystick_extended_keys = [False]

    def debug_print(msg: str) -> None:
        if debug_enabled:
            print(msg)

    def on_telemetry(snap: TelemetrySnapshot) -> None:
        if not telemetry_print[0]:
            return
        now = time.time()
        with telemetry_lock:
            if telemetry_state["window_start"] is None:
                telemetry_state["window_start"] = now
                telemetry_state["window_count"] = 0
            telemetry_state["window_count"] += 1
            window_dt = now - telemetry_state["window_start"]
            if window_dt >= telemetry_state["freq_window"]:
                telemetry_state["freq_hz"] = telemetry_state["window_count"] / window_dt
                telemetry_state["window_start"] = now
                telemetry_state["window_count"] = 0
            telemetry_state["latest_snap"] = snap

        if telemetry_style[0] == "stream":
            # Stream output: one line per frame
            freq = telemetry_state["freq_hz"]
            text = (
                f"Telemetry[{snap.protocol}] freq≈{freq:.1f}Hz ts={snap.timestamp:.3f} "
                f"{_format_joystick('LJ', snap.joystick_left, extended_keys=joystick_extended_keys[0])} "
                f"{_format_joystick('RJ', snap.joystick_right, extended_keys=joystick_extended_keys[0])} "
                f"EncL={snap.arm_joint_left} EncR={snap.arm_joint_right} "
                f"EncLr={[round(v, 4) for v in snap.arm_joint_left_rad]} "
                f"EncRr={[round(v, 4) for v in snap.arm_joint_right_rad]} "
                f"TorsoAcc={[round(v, 4) for v in snap.torso_acc]} "
                f"TorsoGyro={[round(v, 4) for v in snap.torso_gyro]} "
                f"TorsoQuat={[round(v, 4) for v in snap.torso_quat]} "
                f"ExtraAcc={[round(v, 4) for v in snap.extra_acc]} "
                f"ExtraGyro={[round(v, 4) for v in snap.extra_gyro]} "
                f"ExtraQuat={[round(v, 4) for v in snap.extra_quat]}"
            )
            print(text)

    def _render_line_loop() -> None:
        while not exit_event.is_set():
            if not telemetry_print[0] or telemetry_style[0] != "line":
                time.sleep(0.05)
                continue
            now = time.time()
            if now - telemetry_state["last_render"] < telemetry_state["render_interval"]:
                time.sleep(0.01)
                continue
            telemetry_state["last_render"] = now
            with telemetry_lock:
                snap = telemetry_state["latest_snap"]
                freq = telemetry_state["freq_hz"]
            if snap is None:
                time.sleep(0.05)
                continue
            # Line refresh: clear screen then output full info
            sys.stdout.write("\x1b[?25l")
            sys.stdout.write("\x1b[H\x1b[J")
            sys.stdout.write("=== Qnbot Telemetry ===\n")
            sys.stdout.write(f"Telemetry[{snap.protocol}] freq≈{freq:.1f}Hz\n")
            sys.stdout.write(f"Timestamp: {snap.timestamp:.3f}\n")
            sys.stdout.write(
                f"Left Joystick: {_format_joystick('', snap.joystick_left, extended_keys=joystick_extended_keys[0])}\n"
            )
            sys.stdout.write(
                f"Right Joystick: {_format_joystick('', snap.joystick_right, extended_keys=joystick_extended_keys[0])}\n"
            )
            sys.stdout.write(f"Left Arm Encoder(raw): {snap.arm_joint_left}\n")
            sys.stdout.write(f"Right Arm Encoder(raw): {snap.arm_joint_right}\n")
            sys.stdout.write(f"Left Arm Encoder(rad): {[round(v, 4) for v in snap.arm_joint_left_rad]}\n")
            sys.stdout.write(f"Right Arm Encoder(rad): {[round(v, 4) for v in snap.arm_joint_right_rad]}\n")
            sys.stdout.write(f"Torso IMU Acc: {[round(v, 4) for v in snap.torso_acc]}\n")
            sys.stdout.write(f"Torso IMU Gyro: {[round(v, 4) for v in snap.torso_gyro]}\n")
            sys.stdout.write(f"Torso IMU Quat: {[round(v, 4) for v in snap.torso_quat]}\n")
            sys.stdout.write(f"Extra IMU Acc: {[round(v, 4) for v in snap.extra_acc]}\n")
            sys.stdout.write(f"Extra IMU Gyro: {[round(v, 4) for v in snap.extra_gyro]}\n")
            sys.stdout.write(f"Extra IMU Quat: {[round(v, 4) for v in snap.extra_quat]}\n")
            sys.stdout.write("Hint: press q to exit directly (no Enter needed)\n")
            if stats_provider.get("fn"):
                stats = stats_provider["fn"]()
                p = stats.get("parser", {})
                b = stats.get("bytes_read", {})
                d = stats.get("dispatch", {})
                sys.stdout.write(
                    f"Stats: bytes={b.get('total', 0)} "
                    f"legacy_ok={p.get('legacy_ok', 0)} qntp_ok={p.get('qntp_ok', 0)} "
                    f"drop={p.get('dropped_bytes', 0)} resync={p.get('resyncs', 0)} "
                    f"unk={p.get('unknown_sof', 0)} tail={p.get('legacy_bad_tail', 0)} "
                    f"crc_fail={p.get('qntp_crc_fail', 0)} chk_fail={p.get('legacy_checksum_fail', 0)} "
                    f"len_sw={p.get('legacy_len_switch', 0)} "
                    f"dq={d.get('queue', 0)} dd={d.get('dropped', 0)}\n"
                )
            # Show buffered input or prompt if active
            if input_state.get("prompt_active") or input_state.get("buf"):
                sys.stdout.write(f"qnbot> {input_state.get('buf', '')}\n")
            sys.stdout.write("\x1b[?25h")
            sys.stdout.flush()

    def on_notify(msg: QnTPFrame) -> None:
        if debug_enabled:
            debug_print(
                f"[QnTP] Notify class=0x{msg.msg_class:02X} id=0x{msg.msg_id:02X} "
                f"seq={msg.seq} len={len(msg.payload)} payload={msg.payload.hex()}"
            )

    def on_error(e: Exception) -> None:
        msg = str(e)
        print(f"Failed to open serial port: {msg}")
        print("Check: port may be occupied or does not exist. Make sure no other program is using the serial port.")

    render_thread = threading.Thread(target=_render_line_loop, daemon=True)
    render_thread.start()

    try:
        with QnbotClient(
            port=args.port,
            baudrate=args.baudrate,
            protocol_mode=protocol_mode,
            dispatch_queue_size=args.dispatch_queue_size,
            on_error=on_error,
        ) as client:
            stats_provider["fn"] = client.get_stats
            client.register_telemetry_callback(on_telemetry)
            client.register_notify_callback(on_notify)
            if debug_enabled:
                # CLI debug: print all QnTP send/receive frames
                def _dbg_frame(frame: QnTPFrame) -> None:
                    debug_print(
                        f"[QnTP] type=0x{frame.msg_type:02X} class=0x{frame.msg_class:02X} "
                        f"id=0x{frame.msg_id:02X} seq={frame.seq} len={len(frame.payload)} "
                        f"payload={frame.payload.hex()}"
                    )
                client.register_qntp_callback(_dbg_frame)
                if client._serial is not None:
                    _orig_write = client._serial.write

                    def _dbg_write(data: bytes) -> int:
                        debug_print(f"[QnTP] TX: {data.hex(' ')}")
                        return _orig_write(data)

                    client._serial.write = _dbg_write  # type: ignore

            # System info (QnTP)
            runtime_support: Optional[Dict[str, bool]] = None
            try:
                info = client.get_system_version(timeout=2.0)
                _print_system_info(info)
                joystick_extended_keys[0] = info.device_type in (DEVICE_TYPE_EXO_PLUS, DEVICE_TYPE_EXO_PLUS_WIRELESS)
                caps = client.get_system_capabilities(timeout=2.0)
                runtime_support = _build_runtime_support(info.device_type, caps)
                print(
                    "Device: ",
                    f"type=0x{info.device_type:04X}({_DEVICE_TYPE_NAME.get(info.device_type, 'unknown')})",
                    f"wireless={'on' if runtime_support.get('wireless', True) else 'off'}",
                    f"imu.output={'on' if runtime_support.get('imu_output', True) else 'off'}",
                    f"ext.keys={'on' if joystick_extended_keys[0] else 'off'}",
                )
            except Exception as e:
                print(f"System.GetVersion failed: {e}")

            if args.no_interactive:
                try:
                    if args.duration <= 0:
                        with _TerminalCbreak():
                            while not exit_event.is_set():
                                ch = _read_key_nonblock()
                                if ch and ch.lower() == "q":
                                    exit_event.set()
                                    break
                                time.sleep(0.05)
                    else:
                        t0 = time.time()
                        with _TerminalCbreak():
                            while time.time() - t0 < args.duration and not exit_event.is_set():
                                ch = _read_key_nonblock()
                                if ch and ch.lower() == "q":
                                    exit_event.set()
                                    break
                                time.sleep(0.05)
                except KeyboardInterrupt:
                    pass
            else:
                if telemetry_print[0]:
                    print("Hint: press q to exit directly (no Enter needed)")
                with _TerminalCbreak():
                    _run_interactive(
                        client,
                        telemetry_print,
                        telemetry_style,
                        debug_enabled,
                        exit_event,
                        input_state,
                        runtime_support,
                    )
    except Exception:
        return 1

    return 0


if __name__ == "__main__":
    raise SystemExit(cli_main())
