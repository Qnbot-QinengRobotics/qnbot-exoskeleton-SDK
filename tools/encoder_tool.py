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
    print("[ERROR] pyserial required: pip install pyserial", file=sys.stderr)
    raise


# ANSI color codes (cross-platform)
class Color:
    """ANSI color codes, supports Mac/Linux/Windows 10+"""
    # Enable Windows color support
    if sys.platform == "win32":
        try:
            import ctypes
            kernel32 = ctypes.windll.kernel32
            kernel32.SetConsoleMode(kernel32.GetStdHandle(-11), 7)
        except Exception:
            pass
    
    # Base colors
    RESET = '\033[0m'
    BOLD = '\033[1m'
    DIM = '\033[2m'
    
    # Foreground colors
    BLACK = '\033[30m'
    RED = '\033[31m'
    GREEN = '\033[32m'
    YELLOW = '\033[33m'
    BLUE = '\033[34m'
    MAGENTA = '\033[35m'
    CYAN = '\033[36m'
    WHITE = '\033[37m'
    
    # Bright foreground colors
    BRIGHT_RED = '\033[91m'
    BRIGHT_GREEN = '\033[92m'
    BRIGHT_YELLOW = '\033[93m'
    BRIGHT_BLUE = '\033[94m'
    BRIGHT_MAGENTA = '\033[95m'
    BRIGHT_CYAN = '\033[96m'
    
    @staticmethod
    def disable():
        """Disable colors (for terminals that don't support ANSI)"""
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

# Detect if terminal supports color
if not sys.stdout.isatty() or os.getenv('NO_COLOR'):
    Color.disable()


def colored(text: str, color: str = '', bold: bool = False) -> str:
    """Add color to text"""
    if not color:
        return text
    prefix = f"{Color.BOLD if bold else ''}{color}"
    return f"{prefix}{text}{Color.RESET}"


def print_ok(msg: str):
    """Print success message (green)"""
    print(colored(msg, Color.BRIGHT_GREEN))


def print_err(msg: str):
    """Print error message (red)"""
    print(colored(msg, Color.BRIGHT_RED))


def print_warn(msg: str):
    """Print warning message (yellow)"""
    print(colored(msg, Color.BRIGHT_YELLOW))


def print_info(msg: str):
    """Print info message (blue)"""
    print(colored(msg, Color.BRIGHT_CYAN))


FRAME_HEADER = 0x55
FRAME_TAIL = 0xAA
FRAME_MAX_SIZE = 16

# Function codes
FUNC_READ_REQ = 0x01
FUNC_READ_RESP = 0x01 | 0x04  # 0x05
FUNC_WRITE_REQ = 0x02
FUNC_WRITE_RESP = 0x02 | 0x04  # 0x06

# Register addresses
REG_ADDR_VERSION = 0x00  # Software version (4B, BE)
REG_ADDR_DEVICE_ID = 0x01  # Device ID (1B, low 4 bits)
REG_ADDR_ZERO_OFFSET = 0x02  # Zero offset (2B, BE)
REG_ADDR_ZERO_SET_CURRENT = 0x03  # Set current position as zero (write trigger, no payload)
REG_ADDR_SERIAL_NUMBER = 0x04  # Serial number (6B, BE, read-only, 12-char hex)

# Firmware version definition (format: HW_MAJOR.HW_MINOR.FW_MAJOR.FW_MINOR)
FIRMWARE_VERSION_LATEST = 0x02020103  # HW 2.2 FW 2.2.1.3

# Broadcast address
ADDR_BROADCAST = 0x00

def op_prefix(addr: int) -> str:
    """Generate a colored operation prefix"""
    if addr == ADDR_BROADCAST:
        return colored("[BROADCAST]", Color.BRIGHT_MAGENTA, bold=True)
    else:
        return colored(f"[ID={addr}]", Color.BRIGHT_CYAN, bold=True)


def format_version(ver: int) -> str:
    """Format version number as HW_x.y FW_a.b.
    
    Version format: [HW_MAJOR(1B)][HW_MINOR(1B)][FW_MAJOR(1B)][FW_MINOR(1B)]
    e.g. 0x02020103 = HW 2.2 FW 2.2.1.3
    """
    hw_major = (ver >> 24) & 0xFF
    hw_minor = (ver >> 16) & 0xFF
    fw_major = (ver >> 8) & 0xFF
    fw_minor = ver & 0xFF
    return f"HW{hw_major}.{hw_minor} FW{hw_major}.{hw_minor}.{fw_major}.{fw_minor}"


def format_serial_number(data: bytes) -> str:
    """Format 6-byte serial number data as a 12-character hex string."""
    return "".join(f"{b:02X}" for b in data)


def detect_default_port() -> Optional[str]:
    """Attempt to auto-detect the USB-to-RS485 serial port device."""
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
    # Frame: header | addr_func | data... | xor | tail
    addr_func = pack_addr_func(addr, func)
    xor_val = addr_func
    for b in data:
        xor_val ^= b
    frame = bytes([FRAME_HEADER, addr_func]) + data + bytes([xor_val, FRAME_TAIL])
    if len(frame) > FRAME_MAX_SIZE:
        raise ValueError("frame too long")
    return frame


def try_parse_frames(buf: bytearray) -> List[bytes]:
    """Parse as many complete frames as possible from the buffer, returns a list of frames (raw bytes)."""
    frames = []
    i = 0
    while i + 4 <= len(buf):
        # Find frame header
        if buf[i] != FRAME_HEADER:
            i += 1
            continue
        # Minimum length 4
        # Find frame tail (not crossing FRAME_MAX_SIZE)
        end_limit = min(i + FRAME_MAX_SIZE, len(buf))
        tail_pos = -1
        for j in range(i + 4, end_limit + 1):
            if j <= len(buf) and j - i >= 4:
                # Potential tail at j-1
                if buf[j - 1] == FRAME_TAIL:
                    tail_pos = j - 1
                    break
        if tail_pos == -1:
            break  # Wait for more data
        frame = bytes(buf[i : tail_pos + 1])
        # Verify XOR
        addr_func = frame[1]
        data = frame[2:-2]
        xor_calc = addr_func
        for b in data:
            xor_calc ^= b
        xor_rx = frame[-2]
        if xor_calc == xor_rx:
            frames.append(frame)
            # Remove parsed portion
            del buf[: tail_pos + 1]
            i = 0
        else:
            # Mismatch, discard current header and continue
            i += 1
            del buf[:i]
            i = 0
    return frames


def decode_frame(frame: bytes) -> Tuple[int, int, bytes]:
    """Returns (addr, func, data)"""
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
    """Read angle, returns (resp_id, angle). If broadcast address 0 is used, returns the first responding device ID and angle."""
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
    print("Available serial ports:")
    if not ports:
        print("  (none)\nPlease insert the device or enter the serial port path manually.")
    else:
        for idx, p in enumerate(ports):
            print(f"  [{idx}] {p}")
    while True:
        s = input("Select number or enter device path (Enter to refresh, q to quit):").strip()
        if s == "q":
            return None, default_baud
        if s == "":
            ports = list_all_ports()
            print("\nAvailable serial ports (refreshed):")
            if not ports:
                print("  (none)")
            else:
                for idx, p in enumerate(ports):
                    print(f"  [{idx}] {p}")
            continue
        if s.isdigit():
            i = int(s)
            if 0 <= i < len(ports):
                return ports[i], default_baud
            else:
                print("Invalid number")
                continue
        # Treat as path
        return s, default_baud


def cmd_ui(args):
    # Interactive continuous run mode
    baud = args.baud or 2000000
    port = args.port
    if not port:
        port, baud = choose_port_interactively(baud)
        if not port:
            print("Already exited")
            return 0

    def open_serial(p: str, b: int) -> Optional[serial.Serial]:
        try:
            return serial.Serial(port=p, baudrate=b, timeout=0)
        except Exception as e:
            print(f"[ERR] Failed to open serial port: {e}")
            return None

    ser = open_serial(port, baud)
    if ser is None:
        return 1

    current_id = 1
    polling = False
    poll_interval = 0.05
    
    def print_menu():
        """Print menu."""
        title = colored("\nInteractive mode. Shortcuts:", Color.BRIGHT_BLUE, bold=True)
        print(title)
        print(f"  {colored('0)', Color.YELLOW)} Factory mode (check version -> broadcast set ID -> zero -> switch ID QC)")
        print(f"  {colored('1)', Color.YELLOW)} Toggle angle polling on/off")
        print(f"  {colored('2)', Color.YELLOW)} Set device ID (directed)")
        print(f"  {colored('3)', Color.YELLOW)} Set zero (directed)")
        print(f"  {colored('4)', Color.YELLOW)} Broadcast set device ID")
        print(f"  {colored('5)', Color.YELLOW)} Broadcast set zero")
        print(f"  {colored('6)', Color.YELLOW)} Read register (version/ID/zero/angle/serial, broadcast or directed)")
        print(f"  {colored('7)', Color.YELLOW)} Set current position as zero (directed)")
        print(f"  {colored('8)', Color.YELLOW)} Set current position as zero (broadcast)")
        print(f"  {colored('9)', Color.YELLOW)} Read serial number (directed/broadcast)")
        print(f"  {colored('p)', Color.YELLOW)} Select serial port/baud rate")
        print(f"  {colored('i)', Color.YELLOW)} Change current device ID (script target only, does not write to device)")
        print(f"  {colored('q)', Color.RED)} Quit")

    old_term = None
    quit_all = False
    last_factory_id: Optional[int] = None
    try:
        while True:
            if polling:
                # Set terminal to cbreak when entering polling, support instant key detection
                if old_term is None:
                    try:
                        old_term = termios.tcgetattr(sys.stdin.fileno())
                        tty.setcbreak(sys.stdin.fileno())
                        print("\n[Polling] Press 1 to stop polling, press q to quit tool.", flush=True)
                    except Exception:
                        old_term = None

                result = read_angle(ser, current_id, timeout=0.05)
                if result is not None:
                    rid, ang = result
                    label_id = rid if current_id == ADDR_BROADCAST else current_id
                    print(f"[ID={label_id}] Angle={ang:5d}", end="\r", flush=True)
                else:
                    label_id = '*' if current_id == ADDR_BROADCAST else current_id
                    print(f"[ID={label_id}] Angle=---- ", end="\r", flush=True)

                # Check keyboard
                try:
                    r, _, _ = select.select([sys.stdin], [], [], 0.02)
                    if r:
                        ch = sys.stdin.read(1)
                        if ch == '1':
                            polling = False
                        elif ch.lower() == 'q':
                            quit_all = True
                            polling = False
                    # Brief sleep to avoid CPU hogging
                    time.sleep(0.01)
                except Exception:
                    time.sleep(poll_interval)

                if ser.closed:
                    polling = False

                if not polling:
                    # Restore terminal settings
                    if old_term is not None:
                        try:
                            termios.tcsetattr(sys.stdin.fileno(), termios.TCSADRAIN, old_term)
                        except Exception:
                            pass
                        old_term = None
                    print()  # newline
                    if quit_all:
                        break
            else:
                prefix = op_prefix(current_id)
                cmd = input(f"\n{prefix} Choose operation (0/1/2/3/4/5/6/7/8/9/p/i/q):").strip().lower()
                if cmd == "q":
                    break
                elif cmd == "1":
                    polling = not polling
                    print(f"Polling={'ON' if polling else 'OFF'} (ID={current_id})")
                elif cmd == "2":
                    try:
                        nid = int(input("Enter new device ID (0~15):").strip(), 0) & 0x0F
                        acks = write_register(ser, current_id, REG_ADDR_DEVICE_ID, bytes([nid]))
                        if acks:
                            print_ok(f"{op_prefix(current_id)} [OK] Set device ID={nid} confirmed")
                            current_id = nid
                        else:
                            print_err(f"{op_prefix(current_id)} [ERR] No response")
                    except Exception as e:
                        print_err(f"{op_prefix(current_id)} [ERR] {e}")
                elif cmd == "3":
                    try:
                        zv = int(input("Enter zero value (0~16383):").strip(), 0) & 0x3FFF
                        payload = bytes([(zv >> 8) & 0xFF, zv & 0xFF])
                        acks = write_register(ser, current_id, REG_ADDR_ZERO_OFFSET, payload)
                        if acks:
                            print_ok(f"{op_prefix(current_id)} [OK] Set zero success")
                        else:
                            print_err(f"{op_prefix(current_id)} [ERR] No response")
                    except Exception as e:
                        print_err(f"{op_prefix(current_id)} [ERR] {e}")
                elif cmd == "4":
                    try:
                        nid = int(input("Enter new device ID (0~15), broadcast write:").strip(), 0) & 0x0F
                        acks = write_register(ser, ADDR_BROADCAST, REG_ADDR_DEVICE_ID, bytes([nid]))
                        if acks:
                            ids = ", ".join(str(a) for a in sorted(set(acks)))
                            print_ok(f"{op_prefix(ADDR_BROADCAST)} [OK] Responding devices: {ids}")
                        else:
                            print_err(f"{op_prefix(ADDR_BROADCAST)} [ERR] No response")
                    except Exception as e:
                        print_err(f"{op_prefix(ADDR_BROADCAST)} [ERR] {e}")
                elif cmd == "5":
                    try:
                        zv = int(input("Enter zero value (0~16383), broadcast write:").strip(), 0) & 0x3FFF
                        payload = bytes([(zv >> 8) & 0xFF, zv & 0xFF])
                        acks = write_register(ser, ADDR_BROADCAST, REG_ADDR_ZERO_OFFSET, payload)
                        if acks:
                            ids = ", ".join(str(a) for a in sorted(set(acks)))
                            print_ok(f"{op_prefix(ADDR_BROADCAST)} [OK] Responding devices: {ids}")
                        else:
                            print_err(f"{op_prefix(ADDR_BROADCAST)} [ERR] No response")
                    except Exception as e:
                        print_err(f"{op_prefix(ADDR_BROADCAST)} [ERR] {e}")
                elif cmd == "6":
                    try:
                        scope = input("Read scope: b=broadcast, d=directed:").strip().lower()
                        regn = input("Register (version/id/zero/serial/angle):").strip().lower()
                        addr = ADDR_BROADCAST if scope == "b" else current_id
                        if regn not in ("version", "id", "zero", "serial", "angle"):
                            print("Invalid register")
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
                    # Factory mode: enter target ID -> check version -> broadcast set ID -> delay -> broadcast set current position as zero -> delay -> switch target ID polling QC
                    try:
                        hint = f"{last_factory_id}" if last_factory_id is not None else "(none)"
                        tgt = input(f"Enter target device ID (0~15), last ID={hint}, Enter to use last:").strip()
                        if tgt == "":
                            if last_factory_id is None:
                                print("No previous ID, cancelled")
                                continue
                            target_id = int(last_factory_id) & 0x0F
                        else:
                            target_id = int(tgt, 0) & 0x0F
                    except Exception as e:
                        print(f"[ERR] Invalid target ID: {e}")
                        continue
                    try:
                        # Step 0: Check firmware version
                        print_info(f"{op_prefix(ADDR_BROADCAST)} [STEP] Broadcast check firmware version")
                        ver_results = read_register(ser, ADDR_BROADCAST, REG_ADDR_VERSION, timeout=0.3)
                        if not ver_results:
                            print_warn(f"{op_prefix(ADDR_BROADCAST)} [WARN] No device response detected")
                            confirm = input("Continue? (y/n): ").strip().lower()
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
                                        print_warn(f"{op_prefix(ADDR_BROADCAST)} [WARN] Device ID={raddr} version={ver_str} < latest={latest_str}")
                                        version_ok = False
                                    else:
                                        print_ok(f"{op_prefix(ADDR_BROADCAST)} [OK] Device ID={raddr} version={ver_str}")
                            if not version_ok:
                                confirm = input("Detected old firmware version, continue? (y/n): ").strip().lower()
                                if confirm != 'y':
                                    continue
                        
                        print_info(f"{op_prefix(ADDR_BROADCAST)} [STEP] Broadcast set device ID={target_id}")
                        acks = write_register(ser, ADDR_BROADCAST, REG_ADDR_DEVICE_ID, bytes([target_id]))
                        if not acks:
                            print_err(f"{op_prefix(ADDR_BROADCAST)} [ERR] No response (broadcast set ID)")
                            continue
                        time.sleep(0.2)
                        print_info(f"{op_prefix(ADDR_BROADCAST)} [STEP] Broadcast set current position as zero")
                        acks2 = write_register(ser, ADDR_BROADCAST, REG_ADDR_ZERO_SET_CURRENT, b"")
                        if not acks2:
                            print_err(f"{op_prefix(ADDR_BROADCAST)} [ERR] No response (broadcast set zero)")
                            continue
                        time.sleep(0.2)
                        current_id = target_id
                        last_factory_id = target_id
                        print_info(f"{op_prefix(current_id)} [STEP] Switch to target ID={current_id} for QC (2 seconds)")
                        t0 = time.time()
                        ok_cnt = 0
                        while time.time() - t0 < 2.0:
                            result = read_angle(ser, current_id, timeout=0.05)
                            if result is not None:
                                _, ang = result
                                ok_cnt += 1
                                qc_text = f"[QC][ID={current_id}] Angle={ang:5d}"
                                print(colored(qc_text, Color.CYAN), end="\r", flush=True)
                            else:
                                qc_text = f"[QC][ID={current_id}] Angle=---- "
                                print(colored(qc_text, Color.DIM), end="\r", flush=True)
                            time.sleep(0.05)
                        print()  # newline
                        if ok_cnt > 0:
                            print_ok("[OK] QC passed")
                        else:
                            print_warn("[WARN] No angle data during QC")
                        print_menu()  # redisplay menu
                    except Exception as e:
                        print_err(f"{op_prefix(ADDR_BROADCAST)} [ERR] Auto flow failed: {e}")
                elif cmd == "7":
                    # Directed: set current position as zero
                    try:
                        acks = write_register(ser, current_id, REG_ADDR_ZERO_SET_CURRENT, b"")
                        if acks:
                            print_ok(f"{op_prefix(current_id)} [OK] Set current position as zero success")
                        else:
                            print_err(f"{op_prefix(current_id)} [ERR] No response")
                    except Exception as e:
                        print_err(f"{op_prefix(current_id)} [ERR] {e}")
                elif cmd == "8":
                    # Broadcast: set current position as zero
                    try:
                        acks = write_register(ser, ADDR_BROADCAST, REG_ADDR_ZERO_SET_CURRENT, b"")
                        if acks:
                            ids = ", ".join(str(a) for a in sorted(set(acks)))
                            print_ok(f"{op_prefix(ADDR_BROADCAST)} [OK] Responding devices: {ids}")
                        else:
                            print_err(f"{op_prefix(ADDR_BROADCAST)} [ERR] No response")
                    except Exception as e:
                        print_err(f"{op_prefix(ADDR_BROADCAST)} [ERR] {e}")
                elif cmd == "p":
                    # Re-select serial port/baud rate
                    try:
                        ser.close()
                    except Exception:
                        pass
                    port, baud = choose_port_interactively(baud)
                    if not port:
                        print("Keeping original connection")
                        ser = open_serial(port, baud)
                    else:
                        ser = open_serial(port, baud)
                        if ser is None:
                            print("[ERR] Connection failed, return to menu")
                elif cmd == "i":
                    try:
                        nid = int(input(f"Current ID={current_id}, enter new target ID (0~15):").strip(), 0) & 0x0F
                        current_id = nid
                        print_ok(f"[OK] Switched script target ID={current_id}")
                        print_menu()
                    except Exception as e:
                        print_err(f"[ERR] {e}")
                elif cmd == "9":
                    # Read serial number
                    try:
                        scope = input("Read scope: b=broadcast, d=directed:").strip().lower()
                        addr = ADDR_BROADCAST if scope == "b" else current_id
                        prefix = op_prefix(addr)
                        print_info(f"{prefix} Reading serial number...")
                        res = read_register(ser, addr, REG_ADDR_SERIAL_NUMBER, timeout=0.3)
                        if not res:
                            print_err(f"{prefix} [ERR] No response")
                        else:
                            for (raddr, data) in res:
                                if len(data) >= 6:
                                    sn = format_serial_number(data[:6])
                                    sn_colored = colored(sn, Color.BRIGHT_YELLOW, bold=True)
                                    print(f"{prefix} [RESP] from id={raddr}: SN={sn_colored}")
                                else:
                                    print_warn(f"{prefix} [RESP] from id={raddr}: insufficient data ({len(data)} bytes)")
                    except Exception as e:
                        print_err(f"{op_prefix(current_id if scope != 'b' else ADDR_BROADCAST)} [ERR] {e}")
                else:
                    print("Unknown operation")
    finally:
        # Restore terminal settings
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
        print("No serial port found, use --port to specify, e.g. /dev/tty.usbserial-xxxx")
        return 1
    dev_id = args.id & 0x0F
    baud = args.baud
    interval = max(0.01, args.interval)
    print(f"[INFO] Opening {port} @ {baud}, polling device ID={dev_id}")
    with serial.Serial(port=port, baudrate=baud, timeout=0) as ser:
        try:
            while True:
                result = read_angle(ser, dev_id, timeout=0.05)
                if result is not None:
                    rid, ang = result
                    if dev_id == ADDR_BROADCAST:
                        print(f"{op_prefix(dev_id)} ID={rid} Angle: {ang:5d}", end="\r", flush=True)
                    else:
                        print(f"{op_prefix(dev_id)} Angle: {ang:5d}", end="\r", flush=True)
                else:
                    print(f"{op_prefix(dev_id)} Angle: ---- ", end="\r", flush=True)
                time.sleep(interval)
        except KeyboardInterrupt:
            print("\n[INFO] Stopped polling")
    return 0


def cmd_read(args):
    port = args.port or detect_default_port()
    if not port:
        print("No serial port found, use --port to specify")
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
            # Read angle
            if addr == ADDR_BROADCAST:
                print(f"{op_prefix(addr)} [WARN] Broadcast read angle will receive responses from multiple devices, use --id to specify")
            req = build_frame(addr, FUNC_READ_REQ, b"")
            res = send_and_wait_frames(ser, req, timeout=0.2)
            if not res:
                print(f"{op_prefix(addr)} [ERR] No response")
                return 2
            for (raddr, func, data) in res:
                if func == (FUNC_READ_RESP & 0x0F) and len(data) >= 2:
                    ang = ((data[0] << 8) | data[1]) & 0x3FFF
                    print(f"{op_prefix(addr)} [RESP] from id={raddr}: angle={ang}")
            return 0
        else:
            res = read_register(ser, addr, reg, timeout=0.2)
            if not res:
                print(f"{op_prefix(addr)} [ERR] No response")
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
        print("No serial port found, use --port to specify")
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
            print("Need --value <0~15> to set device ID")
            return 2
        value = int(args.value, 0) & 0x0F
        payload = bytes([value])
    elif args.reg == "zero":
        if args.value is None:
            print("Need --value <0~16383> to set zero")
            return 2
        v = int(args.value, 0) & 0x3FFF
        payload = bytes([(v >> 8) & 0xFF, v & 0xFF])
    elif args.reg == "zero_here":
        payload = b""
    else:
        print("Only supports writing: id / zero / zero_here")
        return 2

    with serial.Serial(port=port, baudrate=baud, timeout=0) as ser:
        acks = write_register(ser, addr, reg, payload, timeout=0.3)
        if not acks:
            print(f"{op_prefix(addr)} [ERR] No write response received (device may be offline or bus conflict)")
            return 3
        if addr == ADDR_BROADCAST:
            ids = ", ".join(str(a) for a in sorted(set(acks)))
            print(f"{op_prefix(addr)} [OK] Broadcast write responded devices: {ids}")
        else:
            print(f"{op_prefix(addr)} [OK] Device {addr} write confirmed")
    return 0


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description="Encoder RS485 Communication Tool (usb2485)")
    p.add_argument("--port", help="Serial port device path, e.g. /dev/tty.usbserial-xxxx")
    p.add_argument("--baud", type=int, default=2000000, help="Baud rate, default 2000000")

    sub = p.add_subparsers(dest="cmd")

    # Common parent parser, allows --port/--baud after subcommands
    common = argparse.ArgumentParser(add_help=False)
    common.add_argument("--port", help="Serial port device path, e.g. /dev/tty.usbserial-xxxx")
    common.add_argument("--baud", type=int, help="Baud rate (overrides global)")

    sp_poll = sub.add_parser("poll", parents=[common], help="Continuously read angle by device ID")
    sp_poll.add_argument("--id", type=int, required=True, help="Device ID (1~15)")
    sp_poll.add_argument("--interval", type=float, default=0.05, help="Read interval in seconds, default 0.05s")
    sp_poll.set_defaults(func=cmd_poll)

    sp_read = sub.add_parser("read", parents=[common], help="Read register or angle")
    sp_read.add_argument("--id", type=int, help="Device ID (1~15), uses broadcast if omitted")
    sp_read.add_argument("--broadcast", action="store_true", help="Use broadcast address 0 to read")
    sp_read.add_argument("--reg", choices=["version", "id", "zero", "serial", "angle"], required=True, help="Register or angle")
    sp_read.set_defaults(func=cmd_read)

    sp_write = sub.add_parser("write", parents=[common], help="Write register (supports broadcast)")
    sp_write.add_argument("--id", type=int, help="Device ID (1~15), alternative to --broadcast")
    sp_write.add_argument("--broadcast", action="store_true", help="Use broadcast write")
    sp_write.add_argument("--reg", choices=["id", "zero", "zero_here"], required=True, help="Register: id/zero/zero_here")
    sp_write.add_argument("--value", help="Write value, id:0~15, zero:0~16383; zero_here not needed")
    sp_write.set_defaults(func=cmd_write)

    sp_ui = sub.add_parser("ui", parents=[common], help="Interactive mode: select port and run operations")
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
        print("\n[INFO] Exiting")
        return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))


