#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Qnbot SDK CLI 工具（交互与可视化输出）。

修订版本：V1.2
修订日期：20260306
作者：杭州启能机器人有限公司

Qnbot SDK 使用示例。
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
# CLI 工具函数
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
    """支持十进制与 0x 开头的十六进制"""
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
    # IMU 输出总开关按能力位图启用（std/plus/rf 均可能支持，最终以固件实现为准）。
    support["imu_output"] = _caps_has_class(caps, MSGCLASS_IMU)
    # Wireless 命令面优先看能力位图，未置位则隐藏。
    support["wireless"] = _caps_has_class(caps, MSGCLASS_WIRELESS)
    return support


def _print_help(runtime_support: Optional[Dict[str, bool]] = None) -> None:
    def _enabled(key: str) -> bool:
        if runtime_support is None:
            return True
        return runtime_support.get(key, True)

    print("可用命令：")
    print("  help                               显示帮助")
    print("  q                                  直接退出（无需回车）")
    print("  exit | quit                        退出")
    print("  sys.version                        获取系统版本")
    print("  sys.status                         获取系统状态（电池/无线/SN/设备名）")
    print("  sys.caps                           获取系统能力位图")
    print("  sys.dfu                            请求进入系统 DFU")
    print("  telemetry on|off                   开关遥测打印")
    print("  telemetry mode line|stream         遥测输出模式（行刷新/持续输出）")
    print("  enc.list                           获取编码器列表")
    print("  enc.info <ch>                      获取单个编码器信息")
    print("  enc.zero.get <ch>                  获取编码器零位")
    print("  enc.zero.set_here <ch>             当前位置设为零位")
    print("  enc.zero.set <ch> <zero_value>     设置编码器零位值")
    print("  imu.list                           获取 IMU 列表")
    print("  imu.info <idx>                     获取单个 IMU 信息")
    print("  imu.mag.start <idx>                开始 IMU 磁力计校准")
    print("  imu.mag.finish <idx>               结束 IMU 磁力计校准")
    if _enabled("imu_output"):
        print("  imu.output.get                     获取全局 IMU 输出总开关状态")
        print("  imu.output.set <0|1> [persist]     设置全局 IMU 输出总开关，persist=0/1，默认 1")
    if _enabled("wireless"):
        print("  wl.status                          获取 Wireless 状态")
        print("  wl.pair.start [role]               启动 Wireless 配对，role=master/slave/direct")
        print("  wl.pair.wait [timeout_s]           等待配对终态")
        print("  wl.pair.run [role] [timeout_s]     启动配对并等待终态")
        print("  wl.pair.cancel                     取消 Wireless 配对")
        print("  wl.reset                           复位 Wireless 模块")
        print("  wl.config.enter                    进入 Wireless 配置态")
        print("  wl.config.exit                     退出 Wireless 配置态")
        print("  wl.stream <enable>                 设置 Wireless 透传开关，enable=0/1")
        print("  wl.push <freq>                     设置 Wireless 推送频率，freq=2/4")
        print("  wl.result <0..5> [peer_name]       写入配对结果与对端设备名")
    print("  stats                              显示解析统计信息")
    if runtime_support is not None and not _enabled("imu_output"):
        print("提示：当前设备未开放 IMU 输出总开关命令（imu.output.*）。")
    if runtime_support is not None and not _enabled("wireless"):
        print("提示：当前设备未开放 Wireless 命令面（wl.*）。")
    if _enabled("wireless"):
        print("示例：wl.pair.start slave | wl.stream 1 | wl.push 4（帮助中的 []/<> 不需要输入）")
    else:
        print("示例：enc.list | imu.list | stats（帮助中的 []/<> 不需要输入）")


def _print_system_info(info: SystemVersionInfo) -> None:
    print(
        "系统版本(System.GetVersion):",
        f"状态=0x{info.status_code:02X}",
        f"协议={info.proto_major}.{info.proto_minor}",
        f"设备=0x{info.device_type:04X}",
        f"平台={info.platform}",
        f"修订={info.revision}",
        f"特性={info.feature}",
        f"构建={info.build}",
    )


def _print_system_status(info: SystemStatusInfo) -> None:
    serial_text = info.serial.decode("ascii", errors="ignore") if info.serial else "-"
    device_name_text = info.device_name if info.device_name else "-"
    if info.battery_percent == BATTERY_PERCENT_CHARGING:
        battery_text = f"{info.battery_mv}mV/充电中"
    else:
        battery_text = f"{info.battery_mv}mV/{info.battery_percent}%"
    print(
        "系统状态(System.Status):",
        f"状态=0x{info.status_code:02X}",
        f"电池={battery_text}",
        f"无线={'已连接' if info.wireless_link_state else '未连接'}",
        f"SN={serial_text}",
        f"Name={device_name_text}",
    )


def _print_caps(caps: SystemCapabilities) -> None:
    print(f"系统能力(System.GetCapabilities): 状态=0x{caps.status_code:02X}")
    print(f"支持位图(32B)={caps.supported_class.hex()}")


def _print_encoder_info(info: EncoderInfo) -> None:
    if info.status_code != 0x00:
        print(f"编码器信息: status=0x{info.status_code:02X}（设备可能不支持）")
        return
    print(
        f"编码器信息: status=0x{info.status_code:02X} "
        f"ch={info.channel_index} id={info.encoder_id} "
        f"hw=0x{info.hw_version:04X} fw=0x{info.fw_version:04X} "
        f"serial={info.serial.hex()}"
    )


def _print_encoder_list(info_list: EncoderInfoList) -> None:
    if info_list.status_code != 0x00:
        print(f"编码器列表: status=0x{info_list.status_code:02X}（设备可能不支持）")
        return
    print(f"编码器列表: status=0x{info_list.status_code:02X} count={len(info_list.entries)}")
    for e in info_list.entries:
        print(
            f"  ch={e.channel_index} id={e.encoder_id} "
            f"hw=0x{e.hw_version:04X} fw=0x{e.fw_version:04X} "
            f"serial={e.serial.hex()}"
        )


def _print_imu_info(info: ImuInfo) -> None:
    if info.status_code != 0x00:
        print(f"IMU 信息: status=0x{info.status_code:02X}（设备可能不支持）")
        return
    print(
        f"IMU 信息: status=0x{info.status_code:02X} "
        f"idx={info.imu_index} version=0x{info.version:08X}"
    )


def _print_imu_list(info_list: ImuInfoList) -> None:
    if info_list.status_code != 0x00:
        print(f"IMU 列表: status=0x{info_list.status_code:02X}（设备可能不支持）")
        return
    print(f"IMU 列表: status=0x{info_list.status_code:02X} count={len(info_list.entries)}")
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
        raise ValueError("role 仅支持 master/slave/direct")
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
    将手柄按键位图解析为可读文本。
    第三位字段按 uint16 位图处理，显示为 hex 与按下 bit 列表。
    约定：按键位为低电平按下（active-low），即 bit=0 表示按下。
    默认展示 B0~B4 五个基础键位；plus/rf 机型可额外启用扩展键位解析。
    """
    return _decode_button_mask_with_profile(mask_value, extended_keys=False)


def _decode_button_mask_with_profile(mask_value: int, extended_keys: bool = False) -> str:
    """
    按机型按键配置解析位图：
    - 基础键位：bit0~bit4 -> B0~B4（active-low）
    - 扩展键位（plus/rf）：bit8~bit12 -> X0~X4（active-low）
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
    解析手柄拨动开关（bit5）。
    约定：bit5=1 表示拨动开关按下/置位，bit5=0 表示释放。
    """
    mask = mask_value & 0xFFFF
    is_on = ((mask >> 5) & 0x01) == 1
    return "ON" if is_on else "OFF"


def _format_joystick(label: str, values: List[int], extended_keys: bool = False) -> str:
    """
    手柄字段可视化：
    [axis0, axis1, key_mask, axis3] -> 轴值 + 按键位图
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
        "Wireless 状态:",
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
        f"配对流程: accept=0x{result.accepted_status:02X} "
        f"elapsed={result.elapsed_s:.2f}s"
    )
    _print_wireless_status(result.final_status)


class _TerminalCbreak:
    """CLI 专用：将终端切换为 cbreak 模式，支持按键无需回车。"""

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
    """CLI 专用：非阻塞读取单个字符，无输入返回 None。"""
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
    """CLI 专用：自定义行输入，支持按 q 直接退出。"""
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
        # 可打印字符
        if " " <= ch <= "~":
            buf.append(ch)
            sys.stdout.write(ch)
            sys.stdout.flush()
            input_state["buf"] = "".join(buf)
    return None


# -----------------------------
# CLI 主流程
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
                        print("用法: telemetry mode line|stream")
                        continue
                    telemetry_style[0] = mode
                    print(f"遥测输出模式已切换为: {telemetry_style[0]}")
                    continue
                if len(parts) != 2 or parts[1].lower() not in ("on", "off"):
                    print("用法: telemetry on|off")
                    print("或  : telemetry mode line|stream")
                    continue
                sub = parts[1].lower()
                telemetry_print[0] = sub == "on"
                print(f"遥测打印已{'开启' if telemetry_print[0] else '关闭'}")
                if telemetry_print[0]:
                    print("提示：按 q 直接退出（无需回车）")
            elif parts[0].lower() == "enc.list":
                _print_encoder_list(client.get_encoder_info_list())
            elif parts[0].lower() == "enc.info":
                if len(parts) != 2:
                    print("用法: enc.info <ch>")
                    continue
                _print_encoder_info(client.get_encoder_info(_parse_int(parts[1])))
            elif parts[0].lower() == "enc.zero.get":
                if len(parts) != 2:
                    print("用法: enc.zero.get <ch>")
                    continue
                res: EncoderZeroValue = client.get_encoder_zero_value(_parse_int(parts[1]))
                print(
                    f"编码器零位: status=0x{res.status_code:02X} "
                    f"ch={res.channel_index} zero={res.zero_value}"
                )
            elif parts[0].lower() == "enc.zero.set_here":
                if len(parts) != 2:
                    print("用法: enc.zero.set_here <ch>")
                    continue
                res: EncoderSetZeroHereResult = client.set_encoder_zero_here(_parse_int(parts[1]))
                if res.angle_raw is None:
                    print(
                        f"设零位: status=0x{res.status_code:02X} "
                        f"ch={res.channel_index} zero={res.zero_offset}"
                    )
                else:
                    print(
                        f"设零位: status=0x{res.status_code:02X} "
                        f"ch={res.channel_index} zero={res.zero_offset} angle={res.angle_raw}"
                    )
            elif parts[0].lower() == "enc.zero.set":
                if len(parts) != 3:
                    print("用法: enc.zero.set <ch> <zero_value>")
                    continue
                res: EncoderSetZeroValueResult = client.set_encoder_zero_value(
                    _parse_int(parts[1]), _parse_int(parts[2])
                )
                print(
                    f"设置零位: status=0x{res.status_code:02X} ch={res.channel_index}"
                )
            elif parts[0].lower() == "imu.list":
                _print_imu_list(client.get_imu_info_list())
            elif parts[0].lower() == "imu.info":
                if len(parts) != 2:
                    print("用法: imu.info <idx>")
                    continue
                _print_imu_info(client.get_imu_info(_parse_int(parts[1])))
            elif parts[0].lower() == "imu.mag.start":
                if len(parts) != 2:
                    print("用法: imu.mag.start <idx>")
                    continue
                res: ImuMagCalibrateResult = client.imu_mag_calibrate(_parse_int(parts[1]), 0x01)
                print(
                    f"开始校准: status=0x{res.status_code:02X} "
                    f"idx={res.imu_index} state={res.state} err=0x{res.error_code:04X}"
                )
                print("操作提示：请缓慢分别绕 X / Y / Z 三个轴旋转设备，让 IMU 在各个方向采集到磁场数据，完成后使用指令结束校准并自动保存参数。")
            elif parts[0].lower() == "imu.mag.finish":
                if len(parts) != 2:
                    print("用法: imu.mag.finish <idx>")
                    continue
                res: ImuMagCalibrateResult = client.imu_mag_calibrate(_parse_int(parts[1]), 0x02)
                print(
                    f"结束校准: status=0x{res.status_code:02X} "
                    f"idx={res.imu_index} state={res.state} err=0x{res.error_code:04X}"
                )
                print("操作提示：已结束校准并保存数据。")
            elif parts[0].lower() == "imu.output.get":
                if runtime_support is not None and not runtime_support.get("imu_output", True):
                    print("当前设备不支持 imu.output 命令（请使用 help 查看可用命令）。")
                    continue
                if len(parts) != 1:
                    print("用法: imu.output.get")
                    continue
                res = client.get_imu_output_enable()
                _print_imu_output_enable("IMU 输出开关", res)
            elif parts[0].lower() == "imu.output.set":
                if runtime_support is not None and not runtime_support.get("imu_output", True):
                    print("当前设备不支持 imu.output 命令（请使用 help 查看可用命令）。")
                    continue
                if len(parts) not in (2, 3):
                    print("用法: imu.output.set <0|1> [persist]，persist 默认 1")
                    continue
                persist = _parse_int(parts[2]) if len(parts) == 3 else 1
                res = client.set_imu_output_enable(
                    _parse_int(parts[1]),
                    persist,
                )
                _print_imu_output_enable("IMU 设置输出开关", res)
            elif parts[0].lower() == "wl.status":
                if runtime_support is not None and not runtime_support.get("wireless", True):
                    print("当前设备不支持 wl 命令（请使用 help 查看可用命令）。")
                    continue
                _print_wireless_status(client.get_wireless_status_info())
            elif parts[0].lower() == "wl.pair.start":
                if runtime_support is not None and not runtime_support.get("wireless", True):
                    print("当前设备不支持 wl 命令（请使用 help 查看可用命令）。")
                    continue
                role_mode = None
                if len(parts) >= 2:
                    role_mode = _pair_role_value(parts[1])
                res = client.wireless_pair_start(role_mode=role_mode)
                _print_wireless_command_result("Wireless.PairStart", res)
                print("提示：该回包仅表示已受理，最终结果请用 wl.status 或 wl.pair.wait 查看。")
            elif parts[0].lower() == "wl.pair.wait":
                if runtime_support is not None and not runtime_support.get("wireless", True):
                    print("当前设备不支持 wl 命令（请使用 help 查看可用命令）。")
                    continue
                timeout_s = float(parts[1]) if len(parts) >= 2 else 35.0
                status = client.wait_wireless_pair_result(timeout=timeout_s)
                _print_wireless_status(status)
            elif parts[0].lower() == "wl.pair.run":
                if runtime_support is not None and not runtime_support.get("wireless", True):
                    print("当前设备不支持 wl 命令（请使用 help 查看可用命令）。")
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
                    print("当前设备不支持 wl 命令（请使用 help 查看可用命令）。")
                    continue
                res = client.wireless_pair_cancel()
                _print_wireless_command_result("Wireless.PairCancel", res)
            elif parts[0].lower() == "wl.reset":
                if runtime_support is not None and not runtime_support.get("wireless", True):
                    print("当前设备不支持 wl 命令（请使用 help 查看可用命令）。")
                    continue
                res = client.wireless_reset()
                _print_wireless_command_result("Wireless.Reset", res)
            elif parts[0].lower() == "wl.config.enter":
                if runtime_support is not None and not runtime_support.get("wireless", True):
                    print("当前设备不支持 wl 命令（请使用 help 查看可用命令）。")
                    continue
                res = client.wireless_enter_config()
                _print_wireless_command_result("Wireless.EnterConfig", res)
            elif parts[0].lower() == "wl.config.exit":
                if runtime_support is not None and not runtime_support.get("wireless", True):
                    print("当前设备不支持 wl 命令（请使用 help 查看可用命令）。")
                    continue
                res = client.wireless_exit_config()
                _print_wireless_command_result("Wireless.ExitConfig", res)
            elif parts[0].lower() == "wl.stream":
                if runtime_support is not None and not runtime_support.get("wireless", True):
                    print("当前设备不支持 wl 命令（请使用 help 查看可用命令）。")
                    continue
                if len(parts) != 2:
                    print("用法: wl.stream <enable>，enable=0/1")
                    continue
                res = client.wireless_set_stream_config(_parse_int(parts[1]))
                _print_wireless_command_result("Wireless.SetStreamConfig", res)
            elif parts[0].lower() == "wl.push":
                if runtime_support is not None and not runtime_support.get("wireless", True):
                    print("当前设备不支持 wl 命令（请使用 help 查看可用命令）。")
                    continue
                if len(parts) != 2:
                    print("用法: wl.push <freq>，freq=2/4")
                    continue
                res = client.wireless_set_push_freq(_parse_int(parts[1]))
                _print_wireless_command_result("Wireless.SetPushFreq", res)
            elif parts[0].lower() == "wl.result":
                if runtime_support is not None and not runtime_support.get("wireless", True):
                    print("当前设备不支持 wl 命令（请使用 help 查看可用命令）。")
                    continue
                if len(parts) < 2:
                    print("用法: wl.result <0..5> [peer_name]")
                    continue
                pair_result = _parse_int(parts[1])
                peer_name = "" if len(parts) < 3 else " ".join(parts[2:])
                res = client.wireless_set_pair_result_info(pair_result, peer_name)
                _print_wireless_command_result("Wireless.SetPairResultInfo", res)
            elif parts[0].lower() == "stats":
                print(client.get_stats())
            else:
                print("未知命令，输入 help 查看可用命令。")
        except Exception as e:
            print(f"执行失败: {e}")
            if debug_enabled:
                print("调试提示：已开启 --debug，可查看原始 QnTP 帧输出。")


def cli_main() -> int:
    import argparse

    parser = argparse.ArgumentParser(description="Qnbot SDK CLI（交互式测试）")
    parser.add_argument("--port", required=True, help="串口路径，例如 /dev/tty.usbmodemXXXX")
    parser.add_argument("--baudrate", type=int, default=2_000_000, help="波特率（USB CDC 实际可忽略）")
    parser.add_argument(
        "--duration",
        type=float,
        default=0.0,
        help="非交互模式下读取遥测的持续时间（秒），0 表示持续直到按 q",
    )
    parser.add_argument(
        "--no-interactive",
        action="store_true",
        help="关闭交互模式，仅按 duration 读取遥测",
    )
    parser.add_argument(
        "--debug",
        action="store_true",
        help="开启 CLI 调试输出（打印原始 QnTP 帧）",
    )
    parser.add_argument(
        "--telemetry-style",
        choices=["line", "stream"],
        default="line",
        help="遥测输出模式：line(行刷新) 或 stream(持续输出)",
    )
    parser.add_argument(
        "--protocol-mode",
        choices=["auto", "legacy", "qntp"],
        default=None,
        help="解析模式（默认 auto）",
    )
    parser.add_argument(
        "--dispatch-queue-size",
        type=int,
        default=2048,
        help="回调分发队列容量（避免回调阻塞接收线程）",
    )
    parser.add_argument(
        "--telemetry-print",
        action="store_true",
        help="交互模式下启动即打印遥测（默认关闭）",
    )
    parser.add_argument(
        "--no-telemetry-print",
        action="store_true",
        help="关闭遥测打印（交互模式下可用 telemetry on|off 打开/关闭）",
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
        "render_interval": 0.1,  # 行刷新节流，避免打印过重影响解码
        "freq_window": 1.0,      # 频率统计窗口（秒）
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
            # 持续输出：每帧一行
            freq = telemetry_state["freq_hz"]
            text = (
                f"遥测[{snap.protocol}] 频率≈{freq:.1f}Hz ts={snap.timestamp:.3f} "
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
            # 行刷新：清屏后输出完整信息
            sys.stdout.write("\x1b[?25l")
            sys.stdout.write("\x1b[H\x1b[J")
            sys.stdout.write("=== Qnbot Telemetry ===\n")
            sys.stdout.write(f"遥测[{snap.protocol}] 频率≈{freq:.1f}Hz\n")
            sys.stdout.write(f"时间戳: {snap.timestamp:.3f}\n")
            sys.stdout.write(
                f"左手柄: {_format_joystick('', snap.joystick_left, extended_keys=joystick_extended_keys[0])}\n"
            )
            sys.stdout.write(
                f"右手柄: {_format_joystick('', snap.joystick_right, extended_keys=joystick_extended_keys[0])}\n"
            )
            sys.stdout.write(f"左臂编码器(原始): {snap.arm_joint_left}\n")
            sys.stdout.write(f"右臂编码器(原始): {snap.arm_joint_right}\n")
            sys.stdout.write(f"左臂编码器(弧度): {[round(v, 4) for v in snap.arm_joint_left_rad]}\n")
            sys.stdout.write(f"右臂编码器(弧度): {[round(v, 4) for v in snap.arm_joint_right_rad]}\n")
            sys.stdout.write(f"躯干IMU Acc: {[round(v, 4) for v in snap.torso_acc]}\n")
            sys.stdout.write(f"躯干IMU Gyro: {[round(v, 4) for v in snap.torso_gyro]}\n")
            sys.stdout.write(f"躯干IMU Quat: {[round(v, 4) for v in snap.torso_quat]}\n")
            sys.stdout.write(f"附加IMU Acc: {[round(v, 4) for v in snap.extra_acc]}\n")
            sys.stdout.write(f"附加IMU Gyro: {[round(v, 4) for v in snap.extra_gyro]}\n")
            sys.stdout.write(f"附加IMU Quat: {[round(v, 4) for v in snap.extra_quat]}\n")
            sys.stdout.write("提示：按 q 直接退出（无需回车）\n")
            if stats_provider.get("fn"):
                stats = stats_provider["fn"]()
                p = stats.get("parser", {})
                b = stats.get("bytes_read", {})
                d = stats.get("dispatch", {})
                sys.stdout.write(
                    f"统计: bytes={b.get('total', 0)} "
                    f"legacy_ok={p.get('legacy_ok', 0)} qntp_ok={p.get('qntp_ok', 0)} "
                    f"drop={p.get('dropped_bytes', 0)} resync={p.get('resyncs', 0)} "
                    f"unk={p.get('unknown_sof', 0)} tail={p.get('legacy_bad_tail', 0)} "
                    f"crc_fail={p.get('qntp_crc_fail', 0)} chk_fail={p.get('legacy_checksum_fail', 0)} "
                    f"len_sw={p.get('legacy_len_switch', 0)} "
                    f"dq={d.get('queue', 0)} dd={d.get('dropped', 0)}\n"
                )
            # 如果命令行有输入内容或正在提示符模式，显示出来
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
        print(f"串口打开失败: {msg}")
        print("提示：端口可能被占用或不存在。请确认没有其它程序占用该串口。")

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
                # CLI 调试：打印所有 QnTP 收发帧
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

            # 系统信息（QnTP）
            runtime_support: Optional[Dict[str, bool]] = None
            try:
                info = client.get_system_version(timeout=2.0)
                _print_system_info(info)
                joystick_extended_keys[0] = info.device_type in (DEVICE_TYPE_EXO_PLUS, DEVICE_TYPE_EXO_PLUS_WIRELESS)
                caps = client.get_system_capabilities(timeout=2.0)
                runtime_support = _build_runtime_support(info.device_type, caps)
                print(
                    "设备识别:",
                    f"type=0x{info.device_type:04X}({_DEVICE_TYPE_NAME.get(info.device_type, 'unknown')})",
                    f"wireless={'on' if runtime_support.get('wireless', True) else 'off'}",
                    f"imu.output={'on' if runtime_support.get('imu_output', True) else 'off'}",
                    f"ext.keys={'on' if joystick_extended_keys[0] else 'off'}",
                )
            except Exception as e:
                print(f"System.GetVersion 失败: {e}")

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
                    print("提示：按 q 直接退出（无需回车）")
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
