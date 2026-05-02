#!/usr/bin/env python3
import argparse
import sys
import time
from typing import List, Optional, Tuple
import select
import tty
import termios
import os

try:
    import serial  # pyserial
    import serial.tools.list_ports as list_ports
except Exception as e:
    print("[ERROR] 需要安装 pyserial: pip install pyserial", file=sys.stderr)
    raise


# ANSI颜色代码（跨平台兼容）
class Color:
    """ANSI颜色代码，支持Mac/Linux/Windows 10+"""
    # 启用Windows颜色支持
    if sys.platform == "win32":
        try:
            import ctypes
            kernel32 = ctypes.windll.kernel32
            kernel32.SetConsoleMode(kernel32.GetStdHandle(-11), 7)
        except Exception:
            pass
    
    # 基础颜色
    RESET = '\033[0m'
    BOLD = '\033[1m'
    DIM = '\033[2m'
    
    # 前景色
    BLACK = '\033[30m'
    RED = '\033[31m'
    GREEN = '\033[32m'
    YELLOW = '\033[33m'
    BLUE = '\033[34m'
    MAGENTA = '\033[35m'
    CYAN = '\033[36m'
    WHITE = '\033[37m'
    
    # 高亮前景色
    BRIGHT_RED = '\033[91m'
    BRIGHT_GREEN = '\033[92m'
    BRIGHT_YELLOW = '\033[93m'
    BRIGHT_BLUE = '\033[94m'
    BRIGHT_MAGENTA = '\033[95m'
    BRIGHT_CYAN = '\033[96m'
    
    @staticmethod
    def disable():
        """禁用颜色（用于不支持ANSI的终端）"""
        Color.RESET = ''
        Color.BOLD = ''
        Color.DIM = ''
        Color.BLACK = ''
        Color.RED = ''
        Color.GREEN = ''
        Color.YELLOW = ''
        Color.BLUE = ''
        Color.MAGENTA = ''
        Color.CYAN = ''
        Color.WHITE = ''
        Color.BRIGHT_RED = ''
        Color.BRIGHT_GREEN = ''
        Color.BRIGHT_YELLOW = ''
        Color.BRIGHT_BLUE = ''
        Color.BRIGHT_MAGENTA = ''
        Color.BRIGHT_CYAN = ''

# 检测终端是否支持颜色
if not sys.stdout.isatty() or os.getenv('NO_COLOR'):
    Color.disable()


def colored(text: str, color: str = '', bold: bool = False) -> str:
    """为文本添加颜色"""
    if not color:
        return text
    prefix = f"{Color.BOLD if bold else ''}{color}"
    return f"{prefix}{text}{Color.RESET}"


def print_ok(msg: str):
    """打印成功信息（绿色）"""
    print(colored(msg, Color.BRIGHT_GREEN))


def print_err(msg: str):
    """打印错误信息（红色）"""
    print(colored(msg, Color.BRIGHT_RED))


def print_warn(msg: str):
    """打印警告信息（黄色）"""
    print(colored(msg, Color.BRIGHT_YELLOW))


def print_info(msg: str):
    """打印提示信息（蓝色）"""
    print(colored(msg, Color.BRIGHT_CYAN))


FRAME_HEADER = 0x55
FRAME_TAIL = 0xAA
FRAME_MAX_SIZE = 16

# 功能码
FUNC_READ_REQ = 0x01
FUNC_READ_RESP = 0x01 | 0x04  # 0x05
FUNC_WRITE_REQ = 0x02
FUNC_WRITE_RESP = 0x02 | 0x04  # 0x06

# 寄存器地址
REG_ADDR_VERSION = 0x00  # 软件版本 (4B, BE)
REG_ADDR_DEVICE_ID = 0x01  # 设备ID (1B, 低4位)
REG_ADDR_ZERO_OFFSET = 0x02  # 零位偏移 (2B, BE)
REG_ADDR_ZERO_SET_CURRENT = 0x03  # 将当前位置设为零位（写入触发，无负载）
REG_ADDR_SERIAL_NUMBER = 0x04  # 序列号 (6B, BE, 只读, 12字符十六进制)

# 固件版本定义（格式：HW_MAJOR.HW_MINOR.FW_MAJOR.FW_MINOR）
FIRMWARE_VERSION_LATEST = 0x02020103  # 硬件2.2 固件2.2.1.3

# 广播地址
ADDR_BROADCAST = 0x00

def op_prefix(addr: int) -> str:
    """生成带颜色的操作前缀"""
    if addr == ADDR_BROADCAST:
        return colored("[BROADCAST]", Color.BRIGHT_MAGENTA, bold=True)
    else:
        return colored(f"[ID={addr}]", Color.BRIGHT_CYAN, bold=True)


def format_version(ver: int) -> str:
    """将版本号格式化为 HW_x.y FW_a.b 形式。
    
    版本号格式: [HW_MAJOR(1B)][HW_MINOR(1B)][FW_MAJOR(1B)][FW_MINOR(1B)]
    例如: 0x02020103 = 硬件2.2 固件2.2.1.3
    """
    hw_major = (ver >> 24) & 0xFF
    hw_minor = (ver >> 16) & 0xFF
    fw_major = (ver >> 8) & 0xFF
    fw_minor = ver & 0xFF
    return f"HW{hw_major}.{hw_minor} FW{hw_major}.{hw_minor}.{fw_major}.{fw_minor}"


def format_serial_number(data: bytes) -> str:
    """将序列号6字节数据格式化为12字符十六进制字符串。"""
    return "".join(f"{b:02X}" for b in data)


def detect_default_port() -> Optional[str]:
    """尝试自动检测USB转485串口设备。"""
    candidates = []
    for p in list_ports.comports():
        name = p.device
        if any(k in name for k in ["usbserial", "usbmodem", "ttyUSB", "ttyACM", "cu.usb"]):
            candidates.append(name)
    return candidates[0] if candidates else None


def list_all_ports() -> List[str]:
    ports: List[str] = []
    for p in list_ports.comports():
        ports.append(p.device)
    return ports


def pack_addr_func(addr: int, func: int) -> int:
    return ((addr & 0x0F) << 4) | (func & 0x0F)


def build_frame(addr: int, func: int, data: bytes) -> bytes:
    # 帧: header | addr_func | data... | xor | tail
    addr_func = pack_addr_func(addr, func)
    xor_val = addr_func
    for b in data:
        xor_val ^= b
    frame = bytes([FRAME_HEADER, addr_func]) + data + bytes([xor_val, FRAME_TAIL])
    if len(frame) > FRAME_MAX_SIZE:
        raise ValueError("frame too long")
    return frame


def try_parse_frames(buf: bytearray) -> List[bytes]:
    """从缓冲区中解析出尽可能多的完整帧，返回帧列表(原始字节)。"""
    frames = []
    i = 0
    while i + 4 <= len(buf):
        # 寻找帧头
        if buf[i] != FRAME_HEADER:
            i += 1
            continue
        # 最短长度 4
        # 寻找帧尾（不跨越FRAME_MAX_SIZE）
        end_limit = min(i + FRAME_MAX_SIZE, len(buf))
        tail_pos = -1
        for j in range(i + 4, end_limit + 1):
            if j <= len(buf) and j - i >= 4:
                # 潜在尾部在 j-1
                if buf[j - 1] == FRAME_TAIL:
                    tail_pos = j - 1
                    break
        if tail_pos == -1:
            break  # 等待更多数据
        frame = bytes(buf[i : tail_pos + 1])
        # 校验XOR
        addr_func = frame[1]
        data = frame[2:-2]
        xor_calc = addr_func
        for b in data:
            xor_calc ^= b
        xor_rx = frame[-2]
        if xor_calc == xor_rx:
            frames.append(frame)
            # 移除已解析部分
            del buf[: tail_pos + 1]
            i = 0
        else:
            # 异常，丢弃当前头，继续
            i += 1
            del buf[:i]
            i = 0
    return frames


def decode_frame(frame: bytes) -> Tuple[int, int, bytes]:
    """返回 (addr, func, data)"""
    if len(frame) < 4 or frame[0] != FRAME_HEADER or frame[-1] != FRAME_TAIL:
        raise ValueError("invalid frame")
    addr_func = frame[1]
    addr = (addr_func >> 4) & 0x0F
    func = addr_func & 0x0F
    data = frame[2:-2]
    return addr, func, data


def send_and_wait_frames(ser: serial.Serial, req: bytes, timeout: float = 0.1) -> List[Tuple[int, int, bytes]]:
    ser.reset_input_buffer()
    ser.write(req)
    ser.flush()
    buf = bytearray()
    t0 = time.time()
    results: List[Tuple[int, int, bytes]] = []
    while time.time() - t0 < timeout:
        n = ser.in_waiting
        if n:
            chunk = ser.read(n)
            buf.extend(chunk)
            frames = try_parse_frames(buf)
            for fr in frames:
                results.append(decode_frame(fr))
        else:
            time.sleep(0.002)
    return results


def read_angle(ser: serial.Serial, dev_id: int, timeout: float = 0.05) -> Optional[Tuple[int, int]]:
    """读取角度，返回 (resp_id, angle)。若使用广播地址0，则返回第一个响应的设备ID与角度。"""
    req = build_frame(dev_id, FUNC_READ_REQ, b"")
    resps = send_and_wait_frames(ser, req, timeout)
    for (addr, func, data) in resps:
        if func == (FUNC_READ_RESP & 0x0F) and len(data) >= 2:
            ang = ((data[0] << 8) | data[1]) & 0x3FFF
            if dev_id == ADDR_BROADCAST:
                return (addr, ang)
            if addr == dev_id:
                return (addr, ang)
    return None


def read_register(ser: serial.Serial, addr: int, reg: int, timeout: float = 0.1) -> List[Tuple[int, bytes]]:
    req = build_frame(addr, FUNC_READ_REQ, bytes([reg]))
    resps = send_and_wait_frames(ser, req, timeout)
    out: List[Tuple[int, bytes]] = []
    for (raddr, func, data) in resps:
        if func == (FUNC_READ_RESP & 0x0F):
            out.append((raddr, data))
    return out


def write_register(ser: serial.Serial, addr: int, reg: int, payload: bytes, timeout: float = 0.1) -> List[int]:
    req = build_frame(addr, FUNC_WRITE_REQ, bytes([reg]) + payload)
    resps = send_and_wait_frames(ser, req, timeout)
    acks: List[int] = []
    for (raddr, func, data) in resps:
        if func == (FUNC_WRITE_RESP & 0x0F):
            acks.append(raddr)
    return acks


def choose_port_interactively(default_baud: int) -> Tuple[Optional[str], int]:
    ports = list_all_ports()
    print("可用串口：")
    if not ports:
        print("  (无)\n请插入设备或手动输入串口路径。")
    else:
        for idx, p in enumerate(ports):
            print(f"  [{idx}] {p}")
    while True:
        s = input("选择编号或输入设备路径 (回车刷新列表，q退出)：").strip()
        if s == "q":
            return None, default_baud
        if s == "":
            ports = list_all_ports()
            print("\n可用串口(刷新)：")
            if not ports:
                print("  (无)")
            else:
                for idx, p in enumerate(ports):
                    print(f"  [{idx}] {p}")
            continue
        if s.isdigit():
            i = int(s)
            if 0 <= i < len(ports):
                return ports[i], default_baud
            else:
                print("无效编号")
                continue
        # 视为路径
        return s, default_baud


def cmd_ui(args):
    # 交互式持续运行模式
    baud = args.baud or 2000000
    port = args.port
    if not port:
        port, baud = choose_port_interactively(baud)
        if not port:
            print("已退出")
            return 0

    def open_serial(p: str, b: int) -> Optional[serial.Serial]:
        try:
            return serial.Serial(port=p, baudrate=b, timeout=0)
        except Exception as e:
            print(f"[ERR] 打开串口失败: {e}")
            return None

    ser = open_serial(port, baud)
    if ser is None:
        return 1

    current_id = 1
    polling = False
    poll_interval = 0.05
    
    def print_menu():
        """打印菜单。"""
        title = colored("\n进入交互模式，快捷键：", Color.BRIGHT_BLUE, bold=True)
        print(title)
        print(f"  {colored('0)', Color.YELLOW)} 工厂模式（检查版本 -> 广播设ID -> 置零 -> 切换ID质检）")
        print(f"  {colored('1)', Color.YELLOW)} 切换轮询角度 开/关")
        print(f"  {colored('2)', Color.YELLOW)} 设置当前设备ID (定向)")
        print(f"  {colored('3)', Color.YELLOW)} 设置零位 (定向)")
        print(f"  {colored('4)', Color.YELLOW)} 广播设置设备ID")
        print(f"  {colored('5)', Color.YELLOW)} 广播设置零位")
        print(f"  {colored('6)', Color.YELLOW)} 读取寄存器 (选择版本/ID/零位/角度/序列号，支持广播或定向)")
        print(f"  {colored('7)', Color.YELLOW)} 将当前位置设为零位 (定向)")
        print(f"  {colored('8)', Color.YELLOW)} 将当前位置设为零位 (广播)")
        print(f"  {colored('9)', Color.YELLOW)} 读取序列号 (定向/广播)")
        print(f"  {colored('p)', Color.YELLOW)} 选择串口/波特率")
        print(f"  {colored('i)', Color.YELLOW)} 修改当前设备ID (仅切换脚本目标，不写入设备)")
        print(f"  {colored('q)', Color.RED)} 退出")
    
    print_menu()

    old_term = None
    quit_all = False
    last_factory_id: Optional[int] = None
    try:
        while True:
            if polling:
                # 进入轮询时设置终端为cbreak，支持按键即时停止
                if old_term is None:
                    try:
                        old_term = termios.tcgetattr(sys.stdin.fileno())
                        tty.setcbreak(sys.stdin.fileno())
                        print("\n[轮询中] 按 1 停止轮询，按 q 退出工具。", flush=True)
                    except Exception:
                        old_term = None

                result = read_angle(ser, current_id, timeout=0.05)
                if result is not None:
                    rid, ang = result
                    label_id = rid if current_id == ADDR_BROADCAST else current_id
                    print(f"[ID={label_id}] 角度={ang:5d}", end="\r", flush=True)
                else:
                    label_id = '*' if current_id == ADDR_BROADCAST else current_id
                    print(f"[ID={label_id}] 角度=---- ", end="\r", flush=True)

                # 检查键盘
                try:
                    r, _, _ = select.select([sys.stdin], [], [], 0.02)
                    if r:
                        ch = sys.stdin.read(1)
                        if ch == '1':
                            polling = False
                        elif ch.lower() == 'q':
                            quit_all = True
                            polling = False
                    # 少量sleep防止占用CPU
                    time.sleep(0.01)
                except Exception:
                    time.sleep(poll_interval)

                if ser.closed:
                    polling = False

                if not polling:
                    # 恢复终端设置
                    if old_term is not None:
                        try:
                            termios.tcsetattr(sys.stdin.fileno(), termios.TCSADRAIN, old_term)
                        except Exception:
                            pass
                        old_term = None
                    print()  # 换行
                    if quit_all:
                        break
            else:
                prefix = op_prefix(current_id)
                cmd = input(f"\n{prefix} 选择操作(0/1/2/3/4/5/6/7/8/9/p/i/q)：").strip().lower()
                if cmd == "q":
                    break
                elif cmd == "1":
                    polling = not polling
                    print(f"轮询={'开启' if polling else '关闭'} (ID={current_id})")
                elif cmd == "2":
                    try:
                        nid = int(input("输入新设备ID(0~15)：").strip(), 0) & 0x0F
                        acks = write_register(ser, current_id, REG_ADDR_DEVICE_ID, bytes([nid]))
                        if acks:
                            print_ok(f"{op_prefix(current_id)} [OK] 设置设备ID={nid} 已确认")
                            current_id = nid
                        else:
                            print_err(f"{op_prefix(current_id)} [ERR] 无响应")
                    except Exception as e:
                        print_err(f"{op_prefix(current_id)} [ERR] {e}")
                elif cmd == "3":
                    try:
                        zv = int(input("输入零位(0~16383)：").strip(), 0) & 0x3FFF
                        payload = bytes([(zv >> 8) & 0xFF, zv & 0xFF])
                        acks = write_register(ser, current_id, REG_ADDR_ZERO_OFFSET, payload)
                        if acks:
                            print_ok(f"{op_prefix(current_id)} [OK] 设置零位成功")
                        else:
                            print_err(f"{op_prefix(current_id)} [ERR] 无响应")
                    except Exception as e:
                        print_err(f"{op_prefix(current_id)} [ERR] {e}")
                elif cmd == "4":
                    try:
                        nid = int(input("输入新设备ID(0~15)，广播写入：").strip(), 0) & 0x0F
                        acks = write_register(ser, ADDR_BROADCAST, REG_ADDR_DEVICE_ID, bytes([nid]))
                        if acks:
                            ids = ", ".join(str(a) for a in sorted(set(acks)))
                            print_ok(f"{op_prefix(ADDR_BROADCAST)} [OK] 响应设备: {ids}")
                        else:
                            print_err(f"{op_prefix(ADDR_BROADCAST)} [ERR] 无响应")
                    except Exception as e:
                        print_err(f"{op_prefix(ADDR_BROADCAST)} [ERR] {e}")
                elif cmd == "5":
                    try:
                        zv = int(input("输入零位(0~16383)，广播写入：").strip(), 0) & 0x3FFF
                        payload = bytes([(zv >> 8) & 0xFF, zv & 0xFF])
                        acks = write_register(ser, ADDR_BROADCAST, REG_ADDR_ZERO_OFFSET, payload)
                        if acks:
                            ids = ", ".join(str(a) for a in sorted(set(acks)))
                            print_ok(f"{op_prefix(ADDR_BROADCAST)} [OK] 响应设备: {ids}")
                        else:
                            print_err(f"{op_prefix(ADDR_BROADCAST)} [ERR] 无响应")
                    except Exception as e:
                        print_err(f"{op_prefix(ADDR_BROADCAST)} [ERR] {e}")
                elif cmd == "6":
                    try:
                        scope = input("读取范围：b=广播, d=定向：").strip().lower()
                        regn = input("寄存器(version/id/zero/serial/angle)：").strip().lower()
                        addr = ADDR_BROADCAST if scope == "b" else current_id
                        if regn not in ("version", "id", "zero", "serial", "angle"):
                            print("无效寄存器")
                            continue
                        class A: pass
                        a = A()
                        a.port = port
                        a.baud = baud
                        a.id = addr
                        a.broadcast = (addr == ADDR_BROADCAST)
                        a.reg = regn
                        cmd_read(a)
                    except Exception as e:
                        print(f"{op_prefix(current_id if scope != 'b' else ADDR_BROADCAST)} [ERR] {e}")
                elif cmd in ("0", ""):
                    # 工厂模式：输入目标ID(默认使用上次设置ID) -> 检查版本 -> 广播设ID -> 延时 -> 广播将当前位置设零 -> 延时 -> 切换目标ID轮询质检
                    try:
                        hint = f"{last_factory_id}" if last_factory_id is not None else "无"
                        tgt = input(f"输入目标设备ID(0~15)，上次ID={hint}，直接回车默认使用上次ID：").strip()
                        if tgt == "":
                            if last_factory_id is None:
                                print("未有上次ID，已取消")
                                continue
                            target_id = int(last_factory_id) & 0x0F
                        else:
                            target_id = int(tgt, 0) & 0x0F
                    except Exception as e:
                        print(f"[ERR] 目标ID无效: {e}")
                        continue
                    try:
                        # 步骤0：检查固件版本
                        print_info(f"{op_prefix(ADDR_BROADCAST)} [STEP] 广播检查固件版本")
                        ver_results = read_register(ser, ADDR_BROADCAST, REG_ADDR_VERSION, timeout=0.3)
                        if not ver_results:
                            print_warn(f"{op_prefix(ADDR_BROADCAST)} [WARN] 未检测到设备响应")
                            confirm = input("是否继续？(y/n): ").strip().lower()
                            if confirm != 'y':
                                continue
                        else:
                            version_ok = True
                            for (raddr, data) in ver_results:
                                if len(data) >= 4:
                                    ver = (data[0] << 24) | (data[1] << 16) | (data[2] << 8) | data[3]
                                    ver_str = format_version(ver)
                                    latest_str = format_version(FIRMWARE_VERSION_LATEST)
                                    if ver < FIRMWARE_VERSION_LATEST:
                                        print_warn(f"{op_prefix(ADDR_BROADCAST)} [WARN] 设备ID={raddr} 版本={ver_str} < 最新={latest_str}")
                                        version_ok = False
                                    else:
                                        print_ok(f"{op_prefix(ADDR_BROADCAST)} [OK] 设备ID={raddr} 版本={ver_str}")
                            if not version_ok:
                                confirm = input("检测到旧版本固件，是否继续？(y/n): ").strip().lower()
                                if confirm != 'y':
                                    continue
                        
                        print_info(f"{op_prefix(ADDR_BROADCAST)} [STEP] 广播设置设备ID={target_id}")
                        acks = write_register(ser, ADDR_BROADCAST, REG_ADDR_DEVICE_ID, bytes([target_id]))
                        if not acks:
                            print_err(f"{op_prefix(ADDR_BROADCAST)} [ERR] 无响应(广播设ID)")
                            continue
                        time.sleep(0.2)
                        print_info(f"{op_prefix(ADDR_BROADCAST)} [STEP] 广播将当前位置设为零位")
                        acks2 = write_register(ser, ADDR_BROADCAST, REG_ADDR_ZERO_SET_CURRENT, b"")
                        if not acks2:
                            print_err(f"{op_prefix(ADDR_BROADCAST)} [ERR] 无响应(广播设零)")
                            continue
                        time.sleep(0.2)
                        current_id = target_id
                        last_factory_id = target_id
                        print_info(f"{op_prefix(current_id)} [STEP] 切换到目标ID={current_id} 进行质检(2秒)")
                        t0 = time.time()
                        ok_cnt = 0
                        while time.time() - t0 < 2.0:
                            result = read_angle(ser, current_id, timeout=0.05)
                            if result is not None:
                                _, ang = result
                                ok_cnt += 1
                                qc_text = f"[QC][ID={current_id}] 角度={ang:5d}"
                                print(colored(qc_text, Color.CYAN), end="\r", flush=True)
                            else:
                                qc_text = f"[QC][ID={current_id}] 角度=---- "
                                print(colored(qc_text, Color.DIM), end="\r", flush=True)
                            time.sleep(0.05)
                        print()  # 换行
                        if ok_cnt > 0:
                            print_ok("[OK] 质检完成")
                        else:
                            print_warn("[WARN] 质检期间未读到角度")
                        print_menu()  # 重新显示菜单
                    except Exception as e:
                        print_err(f"{op_prefix(ADDR_BROADCAST)} [ERR] 自动化流程失败: {e}")
                elif cmd == "7":
                    # 定向：将当前位置设为零位
                    try:
                        acks = write_register(ser, current_id, REG_ADDR_ZERO_SET_CURRENT, b"")
                        if acks:
                            print_ok(f"{op_prefix(current_id)} [OK] 将当前位置设为零位成功")
                        else:
                            print_err(f"{op_prefix(current_id)} [ERR] 无响应")
                    except Exception as e:
                        print_err(f"{op_prefix(current_id)} [ERR] {e}")
                elif cmd == "8":
                    # 广播：将当前位置设为零位
                    try:
                        acks = write_register(ser, ADDR_BROADCAST, REG_ADDR_ZERO_SET_CURRENT, b"")
                        if acks:
                            ids = ", ".join(str(a) for a in sorted(set(acks)))
                            print_ok(f"{op_prefix(ADDR_BROADCAST)} [OK] 响应设备: {ids}")
                        else:
                            print_err(f"{op_prefix(ADDR_BROADCAST)} [ERR] 无响应")
                    except Exception as e:
                        print_err(f"{op_prefix(ADDR_BROADCAST)} [ERR] {e}")
                elif cmd == "p":
                    # 重新选择串口/波特率
                    try:
                        ser.close()
                    except Exception:
                        pass
                    port, baud = choose_port_interactively(baud)
                    if not port:
                        print("保持原连接")
                        ser = open_serial(port, baud)
                    else:
                        ser = open_serial(port, baud)
                        if ser is None:
                            print("[ERR] 连接失败，返回菜单")
                elif cmd == "i":
                    try:
                        nid = int(input(f"当前ID={current_id}，输入新目标ID(0~15)：").strip(), 0) & 0x0F
                        current_id = nid
                        print_ok(f"[OK] 切换脚本目标ID={current_id}")
                        print_menu()
                    except Exception as e:
                        print_err(f"[ERR] {e}")
                elif cmd == "9":
                    # 读取序列号
                    try:
                        scope = input("读取范围：b=广播, d=定向：").strip().lower()
                        addr = ADDR_BROADCAST if scope == "b" else current_id
                        prefix = op_prefix(addr)
                        print_info(f"{prefix} 读取序列号...")
                        res = read_register(ser, addr, REG_ADDR_SERIAL_NUMBER, timeout=0.3)
                        if not res:
                            print_err(f"{prefix} [ERR] 无响应")
                        else:
                            for (raddr, data) in res:
                                if len(data) >= 6:
                                    sn = format_serial_number(data[:6])
                                    sn_colored = colored(sn, Color.BRIGHT_YELLOW, bold=True)
                                    print(f"{prefix} [RESP] from id={raddr}: SN={sn_colored}")
                                else:
                                    print_warn(f"{prefix} [RESP] from id={raddr}: 数据不足 ({len(data)}字节)")
                    except Exception as e:
                        print_err(f"{op_prefix(current_id if scope != 'b' else ADDR_BROADCAST)} [ERR] {e}")
                else:
                    print("未知操作")
    finally:
        # 恢复终端设置
        if old_term is not None:
            try:
                termios.tcsetattr(sys.stdin.fileno(), termios.TCSADRAIN, old_term)
            except Exception:
                pass
        try:
            ser.close()
        except Exception:
            pass
    return 0


def cmd_poll(args):
    port = args.port or detect_default_port()
    if not port:
        print("未找到串口，请使用 --port 指定，如 /dev/tty.usbserial-xxxx")
        return 1
    dev_id = args.id & 0x0F
    baud = args.baud
    interval = max(0.01, args.interval)
    print(f"[INFO] 打开串口 {port} @ {baud}，轮询设备ID={dev_id}")
    with serial.Serial(port=port, baudrate=baud, timeout=0) as ser:
        try:
            while True:
                result = read_angle(ser, dev_id, timeout=0.05)
                if result is not None:
                    rid, ang = result
                    if dev_id == ADDR_BROADCAST:
                        print(f"{op_prefix(dev_id)} ID={rid} 角度: {ang:5d}", end="\r", flush=True)
                    else:
                        print(f"{op_prefix(dev_id)} 角度: {ang:5d}", end="\r", flush=True)
                else:
                    print(f"{op_prefix(dev_id)} 角度: ---- ", end="\r", flush=True)
                time.sleep(interval)
        except KeyboardInterrupt:
            print("\n[INFO] 停止轮询")
    return 0


def cmd_read(args):
    port = args.port or detect_default_port()
    if not port:
        print("未找到串口，请使用 --port 指定")
        return 1
    addr = ADDR_BROADCAST if args.broadcast else (args.id & 0x0F)
    reg_map = {
        "version": REG_ADDR_VERSION,
        "id": REG_ADDR_DEVICE_ID,
        "zero": REG_ADDR_ZERO_OFFSET,
        "serial": REG_ADDR_SERIAL_NUMBER,
        "angle": None,
    }
    reg = reg_map[args.reg]
    baud = args.baud
    with serial.Serial(port=port, baudrate=baud, timeout=0) as ser:
        if reg is None:
            # 读取角度
            if addr == ADDR_BROADCAST:
                print(f"{op_prefix(addr)} [WARN] 广播读取角度会收到多个设备响应，建议指定 --id")
            req = build_frame(addr, FUNC_READ_REQ, b"")
            res = send_and_wait_frames(ser, req, timeout=0.2)
            if not res:
                print(f"{op_prefix(addr)} [ERR] 无响应")
                return 2
            for (raddr, func, data) in res:
                if func == (FUNC_READ_RESP & 0x0F) and len(data) >= 2:
                    ang = ((data[0] << 8) | data[1]) & 0x3FFF
                    print(f"{op_prefix(addr)} [RESP] from id={raddr}: angle={ang}")
            return 0
        else:
            res = read_register(ser, addr, reg, timeout=0.2)
            if not res:
                print(f"{op_prefix(addr)} [ERR] 无响应")
                return 2
            for (raddr, data) in res:
                if reg == REG_ADDR_VERSION and len(data) >= 4:
                    ver = (data[0] << 24) | (data[1] << 16) | (data[2] << 8) | data[3]
                    ver_str = format_version(ver)
                    print(f"{op_prefix(addr)} [RESP] from id={raddr}: version={ver_str} (0x{ver:08X})")
                elif reg == REG_ADDR_DEVICE_ID and len(data) >= 1:
                    print(f"{op_prefix(addr)} [RESP] from id={raddr}: device_id={data[0] & 0x0F}")
                elif reg == REG_ADDR_ZERO_OFFSET and len(data) >= 2:
                    zero = (data[0] << 8) | data[1]
                    print(f"{op_prefix(addr)} [RESP] from id={raddr}: zero_offset={zero}")
                elif reg == REG_ADDR_SERIAL_NUMBER and len(data) >= 6:
                    sn = format_serial_number(data[:6])
                    print(f"{op_prefix(addr)} [RESP] from id={raddr}: serial_number={sn}")
                else:
                    print(f"{op_prefix(addr)} [RESP] from id={raddr}: raw={data.hex()}")
    return 0


def cmd_write(args):
    port = args.port or detect_default_port()
    if not port:
        print("未找到串口，请使用 --port 指定")
        return 1
    addr = ADDR_BROADCAST if args.broadcast else (args.id & 0x0F)
    baud = args.baud
    reg_map = {
        "id": REG_ADDR_DEVICE_ID,
        "zero": REG_ADDR_ZERO_OFFSET,
        "zero_here": REG_ADDR_ZERO_SET_CURRENT,
    }
    reg = reg_map[args.reg]
    if args.reg == "id":
        if args.value is None:
            print("需要 --value <0~15> 设置设备ID")
            return 2
        value = int(args.value, 0) & 0x0F
        payload = bytes([value])
    elif args.reg == "zero":
        if args.value is None:
            print("需要 --value <0~16383> 设置零位")
            return 2
        v = int(args.value, 0) & 0x3FFF
        payload = bytes([(v >> 8) & 0xFF, v & 0xFF])
    elif args.reg == "zero_here":
        payload = b""
    else:
        print("仅支持写入: id / zero / zero_here")
        return 2

    with serial.Serial(port=port, baudrate=baud, timeout=0) as ser:
        acks = write_register(ser, addr, reg, payload, timeout=0.3)
        if not acks:
            print(f"{op_prefix(addr)} [ERR] 未收到写入响应(可能设备未在线或总线冲突)")
            return 3
        if addr == ADDR_BROADCAST:
            ids = ", ".join(str(a) for a in sorted(set(acks)))
            print(f"{op_prefix(addr)} [OK] 广播写入已响应的设备: {ids}")
        else:
            print(f"{op_prefix(addr)} [OK] 设备 {addr} 已确认写入")
    return 0


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description="Encoder RS485 通信工具 (usb2485)")
    p.add_argument("--port", help="串口设备路径，如 /dev/tty.usbserial-xxxx")
    p.add_argument("--baud", type=int, default=2000000, help="波特率，默认 2000000")

    sub = p.add_subparsers(dest="cmd")

    # 公共父解析器，允许在子命令后使用 --port/--baud
    common = argparse.ArgumentParser(add_help=False)
    common.add_argument("--port", help="串口设备路径，如 /dev/tty.usbserial-xxxx")
    common.add_argument("--baud", type=int, help="波特率(覆盖全局)")

    sp_poll = sub.add_parser("poll", parents=[common], help="根据设备ID持续读取角度")
    sp_poll.add_argument("--id", type=int, required=True, help="设备ID(1~15)")
    sp_poll.add_argument("--interval", type=float, default=0.05, help="读取间隔秒，默认0.05s")
    sp_poll.set_defaults(func=cmd_poll)

    sp_read = sub.add_parser("read", parents=[common], help="读取寄存器或角度")
    sp_read.add_argument("--id", type=int, help="设备ID(1~15)，若不指定且 --broadcast 则为广播")
    sp_read.add_argument("--broadcast", action="store_true", help="使用广播地址0读取")
    sp_read.add_argument("--reg", choices=["version", "id", "zero", "serial", "angle"], required=True, help="寄存器或角度")
    sp_read.set_defaults(func=cmd_read)

    sp_write = sub.add_parser("write", parents=[common], help="写寄存器（支持广播）")
    sp_write.add_argument("--id", type=int, help="设备ID(1~15)，与 --broadcast 二选一")
    sp_write.add_argument("--broadcast", action="store_true", help="使用广播写入")
    sp_write.add_argument("--reg", choices=["id", "zero", "zero_here"], required=True, help="寄存器: id/zero/zero_here")
    sp_write.add_argument("--value", help="写入值，id:0~15，zero:0~16383；zero_here不需要")
    sp_write.set_defaults(func=cmd_write)

    sp_ui = sub.add_parser("ui", parents=[common], help="交互式持续运行模式：选择串口并执行操作")
    sp_ui.set_defaults(func=cmd_ui)

    return p


def main(argv: List[str]) -> int:
    parser = build_parser()
    if len(argv) == 0:
        parser.print_help()
        return 0
    args = parser.parse_args(argv)
    if not hasattr(args, "func"):
        parser.print_help()
        return 0
    try:
        return args.func(args)
    except KeyboardInterrupt:
        print("\n[INFO] 退出")
        return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))


