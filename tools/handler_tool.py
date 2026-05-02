#!/usr/bin/env python3
import argparse
import sys
import time
from typing import List, Optional, Tuple
import select
import tty
import termios
import subprocess

try:
	import serial  # pyserial
	import serial.tools.list_ports as list_ports
except Exception as e:
	print("[ERROR] pyserial required: pip install pyserial", file=sys.stderr)
	raise

# Protocol constants
FRAME_HEADER = 0x55
FRAME_TAIL = 0xAA
FRAME_MAX_SIZE = 16

# Function codes
FUNC_READ_REQ = 0x01
FUNC_READ_RESP = 0x01 | 0x04  # 0x05
FUNC_WRITE_REQ = 0x02
FUNC_WRITE_RESP = 0x02 | 0x04  # 0x06

# Register addresses (keep in sync with firmware proto_comm.h)
REG_ADDR_VERSION = 0x00
REG_ADDR_DEVICE_ID = 0x01
# Action write registers (persist current reading)
REG_ADDR_SET_JX_CENTER_CURRENT = 0x10
REG_ADDR_SET_JX_MAX_CURRENT = 0x11
REG_ADDR_SET_JX_MIN_CURRENT = 0x12
REG_ADDR_SET_JY_CENTER_CURRENT = 0x13
REG_ADDR_SET_JY_MAX_CURRENT = 0x14
REG_ADDR_SET_JY_MIN_CURRENT = 0x15
REG_ADDR_SET_TRIG_START_CURRENT = 0x16
REG_ADDR_SET_TRIG_MAX_CURRENT = 0x17
# Read-only calibration query
REG_ADDR_READ_JX_CENTER = 0x20
REG_ADDR_READ_JX_MAX = 0x21
REG_ADDR_READ_JX_MIN = 0x22
REG_ADDR_READ_JY_CENTER = 0x23
REG_ADDR_READ_JY_MAX = 0x24
REG_ADDR_READ_JY_MIN = 0x25
REG_ADDR_READ_TRIG_START = 0x26
REG_ADDR_READ_TRIG_MAX = 0x27
# Calibration output switch (read/write 1B: 0/1)
REG_ADDR_CALIB_OUTPUT_ENABLE = 0x28

# Broadcast address
ADDR_BROADCAST = 0x00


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


def beep(times: int = 1):
	"""Multi-platform beep: macOS uses osascript beep; Windows uses winsound; others use terminal bell"""
	times = max(1, int(times))
	for _ in range(times):
		try:
			if sys.platform.startswith("darwin"):
				subprocess.run(["osascript", "-e", "beep"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
			elif sys.platform.startswith("win"):
				try:
					import winsound
					winsound.Beep(800, 150)
				except Exception:
					sys.stdout.write("\a"); sys.stdout.flush()
			else:
				sys.stdout.write("\a"); sys.stdout.flush()
		except Exception:
			try:
				sys.stdout.write("\a"); sys.stdout.flush()
			except Exception:
				pass
		time.sleep(0.05)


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
	frames = []
	i = 0
	while i + 4 <= len(buf):
		if buf[i] != FRAME_HEADER:
			i += 1
			continue
		end_limit = min(i + FRAME_MAX_SIZE, len(buf))
		tail_pos = -1
		for j in range(i + 4, end_limit + 1):
			if j <= len(buf) and j - i >= 4:
				if buf[j - 1] == FRAME_TAIL:
					tail_pos = j - 1
					break
		if tail_pos == -1:
			break
		frame = bytes(buf[i: tail_pos + 1])
		addr_func = frame[1]
		data = frame[2:-2]
		xor_calc = addr_func
		for b in data:
			xor_calc ^= b
		xor_rx = frame[-2]
		if xor_calc == xor_rx:
			frames.append(frame)
			del buf[: tail_pos + 1]
			i = 0
		else:
			i += 1
			del buf[:i]
			i = 0
	return frames


def decode_frame(frame: bytes) -> Tuple[int, int, bytes]:
	if len(frame) < 4 or frame[0] != FRAME_HEADER or frame[-1] != FRAME_TAIL:
		raise ValueError("invalid frame")
	addr_func = frame[1]
	addr = (addr_func >> 4) & 0x0F
	func = addr_func & 0x0F
	data = frame[2:-2]
	return addr, func, data


def send_and_wait_frames(ser: serial.Serial, req: bytes, timeout: float = 0.15) -> List[Tuple[int, int, bytes]]:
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


def read_register(ser: serial.Serial, addr: int, reg: int, timeout: float = 0.2) -> List[Tuple[int, bytes]]:
	req = build_frame(addr, FUNC_READ_REQ, bytes([reg]))
	resps = send_and_wait_frames(ser, req, timeout)
	out: List[Tuple[int, bytes]] = []
	for (raddr, func, data) in resps:
		if func == (FUNC_READ_RESP & 0x0F):
			out.append((raddr, data))
	return out


def write_register(ser: serial.Serial, addr: int, reg: int, payload: bytes = b"", timeout: float = 0.2) -> List[int]:
	req = build_frame(addr, FUNC_WRITE_REQ, bytes([reg]) + payload)
	resps = send_and_wait_frames(ser, req, timeout)
	acks: List[int] = []
	for (raddr, func, data) in resps:
		if func == (FUNC_WRITE_RESP & 0x0F):
			acks.append(raddr)
	return acks


def read_state(ser: serial.Serial, addr: int, timeout: float = 0.15) -> Optional[Tuple[int, int, int, int, int]]:
	"""
	Read default state frame (no register): returns (resp_id, x, y, btn, trig)
	"""
	req = build_frame(addr, FUNC_READ_REQ, b"")
	resps = send_and_wait_frames(ser, req, timeout)
	for (raddr, func, data) in resps:
		if func == (FUNC_READ_RESP & 0x0F) and len(data) >= 7:
			x = ((data[0] << 8) | data[1]) & 0xFFFF
			y = ((data[2] << 8) | data[3]) & 0xFFFF
			btn = data[4] & 0xFF
			trig = ((data[5] << 8) | data[6]) & 0xFFFF
			return (raddr, x, y, btn, trig)
	return None


def ensure_calib_output_off(ser: serial.Serial, addr: int) -> bool:
	res = read_register(ser, addr, REG_ADDR_CALIB_OUTPUT_ENABLE, timeout=0.2)
	val = None
	for (_, data) in res:
		if len(data) >= 1:
			val = data[0] & 0x01
			break
	if val is None:
		print("[WARN] Could not read calibration output register, continuing", flush=True)
		return False
	if val != 0:
		acks = write_register(ser, addr, REG_ADDR_CALIB_OUTPUT_ENABLE, bytes([0]))
		ok = (addr == ADDR_BROADCAST and len(acks) > 0) or (addr in acks)
		if not ok:
			print("[ERR] Failed to disable calibration output", flush=True)
			return False
	return True


def prompt_live_and_commit(ser: serial.Serial, addr: int, prompt: str, commit_reg: int):
	print(prompt + " (Press Enter to commit, Ctrl+C to cancel)")
	old_term = None
	try:
		old_term = termios.tcgetattr(sys.stdin.fileno())
		tty.setcbreak(sys.stdin.fileno())
	except Exception:
		old_term = None
	try:
		while True:
			st = read_state(ser, addr, timeout=0.08)
			if st is not None:
				_, x, y, btn, trig = st
				print(f"\rX={x:4d}  Y={y:4d}  TRIG={trig:4d}  BTN=0x{btn:02X}      ", end="", flush=True)
			else:
				print("\r(No data)                                           ", end="", flush=True)
			r, _, _ = select.select([sys.stdin], [], [], 0.02)
			if r:
				ch = sys.stdin.read(1)
				if ch == '\n' or ch == '\r':
					break
			time.sleep(0.02)
	finally:
		print()
		if old_term is not None:
			try:
				termios.tcsetattr(sys.stdin.fileno(), termios.TCSADRAIN, old_term)
			except Exception:
				pass
	acks = write_register(ser, addr, commit_reg, b"", timeout=0.3)
	ok = (addr == ADDR_BROADCAST and len(acks) > 0) or (addr in acks)
	print("[OK] Committed" if ok else "[ERR] Commit failed")
	return ok


def qc_check_value(name: str, value: int, target: int, tol: int) -> Tuple[bool, str]:
	ok = abs(int(value) - int(target)) <= tol
	msg = f"{name}: {value} vs {target} (±{tol}) -> {'OK' if ok else 'NG'}"
	return ok, msg


def run_factory(ser: serial.Serial, addr: int):
	print("[STEP 1] Ensure calibration output is 0 (disable mapping)")
	ensure_calib_output_off(ser, addr)
	beep()

	print("[STEP 2] Calibrate center/start (keep still)")
	prompt_live_and_commit(ser, addr, "Keep joystick/trigger still, calibrate X center", REG_ADDR_SET_JX_CENTER_CURRENT)
	prompt_live_and_commit(ser, addr, "Keep joystick/trigger still, calibrate Y center", REG_ADDR_SET_JY_CENTER_CURRENT)
	prompt_live_and_commit(ser, addr, "Keep joystick/trigger still, calibrate TRIGGER start", REG_ADDR_SET_TRIG_START_CURRENT)
	beep()

	print("[STEP 3] Calibrate extremes (move/pull as prompted)")
	print("Hint: X max (move left), press Enter when ready")
	prompt_live_and_commit(ser, addr, "Push joystick to X max (left)", REG_ADDR_SET_JX_MAX_CURRENT)
	print("Hint: X min (move right), press Enter when ready")
	prompt_live_and_commit(ser, addr, "Push joystick to X min (right)", REG_ADDR_SET_JX_MIN_CURRENT)
	print("Hint: Y max (move up), press Enter when ready")
	prompt_live_and_commit(ser, addr, "Push joystick to Y max (up)", REG_ADDR_SET_JY_MAX_CURRENT)
	print("Hint: Y min (move down), press Enter when ready")
	prompt_live_and_commit(ser, addr, "Push joystick to Y min (down)", REG_ADDR_SET_JY_MIN_CURRENT)
	print("Hint: Trigger max (squeeze fully), press Enter when ready")
	prompt_live_and_commit(ser, addr, "Squeeze trigger to maximum", REG_ADDR_SET_TRIG_MAX_CURRENT)
	beep()

	print("[STEP 4] QC verification: enable mapping output")
	acks = write_register(ser, addr, REG_ADDR_CALIB_OUTPUT_ENABLE, bytes([1]), timeout=0.3)
	ok = (addr == ADDR_BROADCAST and len(acks) > 0) or (addr in acks)
	if not ok:
		print("[ERR] Failed to enable mapping output, terminating QC")
		return 2
	beep()

	print("Perform the following poses and press Enter after each is stable:")
	def wait_enter(label: str) -> Optional[Tuple[int,int,int,int,int]]:
		print(f" - {label}: press Enter to sample when stable")
		old_term = None
		try:
			old_term = termios.tcgetattr(sys.stdin.fileno())
			tty.setcbreak(sys.stdin.fileno())
		except Exception:
			old_term = None
		sample = None
		try:
			while True:
				st = read_state(ser, addr, timeout=0.08)
				if st is not None:
					_, x, y, btn, trig = st
					print(f"\rX={x:4d}  Y={y:4d}  TRIG={trig:4d}  BTN=0x{btn:02X}      ", end="", flush=True)
					sample = st
				else:
					print("\r(No data)                                           ", end="", flush=True)
				r, _, _ = select.select([sys.stdin], [], [], 0.02)
				if r:
					ch = sys.stdin.read(1)
					if ch == '\n' or ch == '\r':
						break
				time.sleep(0.02)
		finally:
			print()
			if old_term is not None:
				try:
					termios.tcsetattr(sys.stdin.fileno(), termios.TCSADRAIN, old_term)
				except Exception:
					pass
		return sample

	# Target values and tolerance
	TOL = 120
	targets = [
		("Still (center/start)", 2048, 2048, 512),
		("Trigger max", None, None, 3584),
	]
	results = []
	for label, tx, ty, tt in targets:
		s = wait_enter(label)
		if s is None:
			print("[ERR] No data collected, terminating")
			return 3
		_, x, y, _, trig = s
		local_ok = True
		if tx is not None:
			ok_x, msg_x = qc_check_value(f"{label}/X", x, tx, TOL)
			results.append(msg_x); local_ok = local_ok and ok_x
		if ty is not None:
			ok_y, msg_y = qc_check_value(f"{label}/Y", y, ty, TOL)
			results.append(msg_y); local_ok = local_ok and ok_y
		if tt is not None:
			ok_t, msg_t = qc_check_value(f"{label}/TRIG", trig, tt, TOL)
			results.append(msg_t); local_ok = local_ok and ok_t
		if not local_ok:
			results.append(f"{label}: NG")

	# Append: rotation 6-second extreme range QC (does not replace pose QC)
	print("Rotation QC: continuously rotate joystick for ~6 seconds to detect output extreme range.")
	t0 = time.time()
	qc_min_x, qc_max_x = 0xFFFF, 0
	qc_min_y, qc_max_y = 0xFFFF, 0
	while time.time() - t0 < 6.0:
		st = read_state(ser, addr, timeout=0.08)
		if st is not None:
			_, x, y, _, _ = st
			if x < qc_min_x: qc_min_x = x
			if x > qc_max_x: qc_max_x = x
			if y < qc_min_y: qc_min_y = y
			if y > qc_max_y: qc_max_y = y
		time.sleep(0.01)
	# Append extreme range QC results
	_, msg1 = qc_check_value("X Left Max/X", qc_max_x, 3848, TOL); results.append(msg1)
	_, msg2 = qc_check_value("X Right Min/X", qc_min_x, 248, TOL);  results.append(msg2)
	_, msg3 = qc_check_value("Y Up Max/Y", qc_max_y, 3848, TOL); results.append(msg3)
	_, msg4 = qc_check_value("Y Down Min/Y", qc_min_y, 248, TOL);  results.append(msg4)

	print("\n[STEP 5] QC Results")
	all_ok = True
	for line in results:
		print("  - " + line)
		if line.endswith("NG"):
			all_ok = False
	print("\nFinal result: " + ("PASS" if all_ok else "FAIL"))
	beep(2)
	return 0 if all_ok else 4


def run_calib_joystick(ser: serial.Serial, addr: int):
	print("[Joystick] Disable mapping output first")
	ensure_calib_output_off(ser, addr)
	prompt_live_and_commit(ser, addr, "Keep still -> calibrate X center", REG_ADDR_SET_JX_CENTER_CURRENT)
	prompt_live_and_commit(ser, addr, "Keep still -> calibrate Y center", REG_ADDR_SET_JY_CENTER_CURRENT)
	beep()
	prompt_live_and_commit(ser, addr, "Push X to max (left)", REG_ADDR_SET_JX_MAX_CURRENT)
	prompt_live_and_commit(ser, addr, "Push X to min (right)", REG_ADDR_SET_JX_MIN_CURRENT)
	prompt_live_and_commit(ser, addr, "Push Y to max (up)", REG_ADDR_SET_JY_MAX_CURRENT)
	prompt_live_and_commit(ser, addr, "Push Y to min (down)", REG_ADDR_SET_JY_MIN_CURRENT)
	print("[Joystick] Done")
	beep(2)
	return 0


def run_calib_trigger(ser: serial.Serial, addr: int):
	print("[Trigger] Disable mapping output first")
	ensure_calib_output_off(ser, addr)
	prompt_live_and_commit(ser, addr, "Keep still -> calibrate TRIGGER start", REG_ADDR_SET_TRIG_START_CURRENT)
	prompt_live_and_commit(ser, addr, "Squeeze trigger -> calibrate TRIGGER max", REG_ADDR_SET_TRIG_MAX_CURRENT)
	print("[Trigger] Done")
	beep(2)
	return 0


def run_smart_calib(ser: serial.Serial, addr: int):
	print("[Smart] Ensure calibration output is 0 (disable mapping)")
	ensure_calib_output_off(ser, addr)

	# 0) Tool: wait for Enter then sample mean over duration_s seconds
	def sample_mean(duration_s: float) -> Optional[Tuple[int,int,int,int,int]]:
		print("   Press Enter to start sampling...")
		try:
			old_term = termios.tcgetattr(sys.stdin.fileno())
			tty.setcbreak(sys.stdin.fileno())
		except Exception:
			old_term = None
		try:
			# Wait for Enter, display current value in real-time
			while True:
				r, _, _ = select.select([sys.stdin], [], [], 0.05)
				if r:
					ch = sys.stdin.read(1)
					if ch == '\n' or ch == '\r':
						break
				st = read_state(ser, addr, timeout=0.06)
				if st:
					_, x, y, btn, trig = st
					print(f"\rCurrent: X={x:4d} Y={y:4d} TRIG={trig:4d}      ", end="", flush=True)
			print()
			# Sample
			t0 = time.time()
			samples: List[Tuple[int,int,int,int,int]] = []
			while time.time() - t0 < duration_s:
				st = read_state(ser, addr, timeout=0.06)
				if st:
					samples.append(st)
				time.sleep(0.02)
			if not samples:
				return None
			# Mean (average by field)
			ax = int(sum(s[1] for s in samples) / len(samples))
			ay = int(sum(s[2] for s in samples) / len(samples))
			ab = int(sum(s[3] for s in samples) / len(samples))
			at = int(sum(s[4] for s in samples) / len(samples))
			return (samples[-1][0], ax, ay, ab, at)
		finally:
			if old_term is not None:
				try:
					termios.tcsetattr(sys.stdin.fileno(), termios.TCSADRAIN, old_term)
				except Exception:
					pass

	# 1) Slight left slide -> spring back stationary -> sample 1s (mean)
	print("[Smart] Step 1: Slightly slide joystick left then release, confirm spring-back stillness.")
	res_left = sample_mean(1.0)
	if not res_left:
		print("[ERR] Left slide stationary sampling failed")
		return 2
	_, x_left, y_left_echo, _, trig_l = res_left
	beep()

	# 2) Slight right slide -> spring back stationary -> sample 1s (mean)
	print("[Smart] Step 2: Slightly slide joystick right then release, confirm spring-back stillness.")
	res_right = sample_mean(1.0)
	if not res_right:
		print("[ERR] Right slide stationary sampling failed")
		return 2
	_, x_right, y_right_echo, _, trig_r = res_right
	beep()

	# Determine X center from left/right stationary means; record TriggerStart ref (average of left/right means)
	est_cx = int(round((x_left + x_right) / 2.0))
	ref_trig_start = int(round((trig_l + trig_r) / 2.0))
	print(f"[Smart] X_center={est_cx} (determined by left/right stationary means), TriggerStart≈{ref_trig_start}")
	beep()

	# 3) Slight up slide -> spring back stationary; slight down slide -> spring back stationary; each sample 1s, determine Y center
	print("[Smart] Step 3: Slightly slide joystick up then release, confirm spring-back stillness.")
	res_up = sample_mean(1.0)
	if not res_up:
		print("[ERR] Up slide stationary sampling failed")
		return 3
	_, x_up_echo, y_up, _, trig_u = res_up
	print("[Smart] Step 4: Slightly slide joystick down then release, confirm spring-back stillness.")
	res_down = sample_mean(1.0)
	if not res_down:
		print("[ERR] Down slide stationary sampling failed")
		return 3
	_, x_down_echo, y_down, _, trig_d = res_down
	est_cy = int(round((y_up + y_down) / 2.0))
	print(f"[Smart] Y_center={est_cy} (determined by up/down stationary means)")
	beep()

	# 5) Rotation coverage sampling to determine X/Y min/max
	print("[Smart] Step 5: Rotate joystick to cover all directions, auto-ends after 6 seconds...")
	min_x, max_x = 0xFFFF, 0
	min_y, max_y = 0xFFFF, 0
	t0 = time.time()
	while time.time() - t0 < 6.0:
		st = read_state(ser, addr, timeout=0.06)
		if st:
			_, x, y, _, _ = st
			if x < min_x: min_x = x
			if x > max_x: max_x = x
			if y < min_y: min_y = y
			if y > max_y: max_y = y
		time.sleep(0.01)
	if min_x > max_x or min_y > max_y:
		print("[ERR] Coverage sampling failed, please retry")
		return 3
	print(f"[Smart] Range: X=({min_x},{max_x}); Y=({min_y},{max_y})")
	beep()

	# 6) Trigger max
	print("[Smart] Step 6: Squeeze trigger fully (max), sampling completes after 5 seconds...")
	trig_max_samples = []
	t0 = time.time()
	while time.time() - t0 < 5.0:
		st = read_state(ser, addr, timeout=0.06)
		if st:
			_, _, _, _, trig = st
			trig_max_samples.append(trig)
		time.sleep(0.02)
	if not trig_max_samples:
		print("[ERR] No trigger samples collected")
		return 4
	est_trig_max = int(max(trig_max_samples))
	print(f"[Smart] TriggerMax≈{est_trig_max}, TriggerStart≈{ref_trig_start}")
	beep()

	# 7) Write registers (direct write: 0x30..0x37, 2B BE), with small delay
	def w16(reg, val):
		val = int(max(0, min(0xFFFF, val)))
		acks = write_register(ser, addr, reg, bytes([(val >> 8) & 0xFF, val & 0xFF]), timeout=0.25)
		ok = (addr == ADDR_BROADCAST and len(acks) > 0) or (addr in acks)
		time.sleep(0.05)
		return ok
	ok_all = True
	ok_all &= w16(0x30, est_cx)  # REG_ADDR_SET_JX_CENTER
	ok_all &= w16(0x31, max_x)   # REG_ADDR_SET_JX_MAX
	ok_all &= w16(0x32, min_x)   # REG_ADDR_SET_JX_MIN
	ok_all &= w16(0x33, est_cy)  # REG_ADDR_SET_JY_CENTER
	ok_all &= w16(0x34, max_y)   # REG_ADDR_SET_JY_MAX
	ok_all &= w16(0x35, min_y)   # REG_ADDR_SET_JY_MIN
	ok_all &= w16(0x36, ref_trig_start)  # REG_ADDR_SET_TRIG_START
	ok_all &= w16(0x37, est_trig_max)    # REG_ADDR_SET_TRIG_MAX
	print("[Smart] Calibration write " + ("succeeded" if ok_all else "has failures"))
	beep()

	# 8) QC: enable mapping, reuse factory QC logic
	print("[Smart] Step 8: Entering QC, enable mapping output")
	acks = write_register(ser, addr, REG_ADDR_CALIB_OUTPUT_ENABLE, bytes([1]), timeout=0.3)
	ok = (addr == ADDR_BROADCAST and len(acks) > 0) or (addr in acks)
	if not ok:
		print("[ERR] Failed to enable mapping output, terminating QC")
		return 5
	beep()

	print("Perform the following poses and press Enter after each is stable:")
	def wait_enter(label: str) -> Optional[Tuple[int,int,int,int,int]]:
		print(f" - {label}: press Enter to sample when stable")
		old_term = None
		try:
			old_term = termios.tcgetattr(sys.stdin.fileno())
			tty.setcbreak(sys.stdin.fileno())
		except Exception:
			old_term = None
		sample = None
		try:
			while True:
				st = read_state(ser, addr, timeout=0.08)
				if st is not None:
					_, x, y, btn, trig = st
					print(f"\rX={x:4d}  Y={y:4d}  TRIG={trig:4d}  BTN=0x{btn:02X}      ", end="", flush=True)
					sample = st
				else:
					print("\r(No data)                                           ", end="", flush=True)
				r, _, _ = select.select([sys.stdin], [], [], 0.02)
				if r:
					ch = sys.stdin.read(1)
					if ch == '\n' or ch == '\r':
						break
				time.sleep(0.02)
		finally:
			print()
			if old_term is not None:
				try:
					termios.tcsetattr(sys.stdin.fileno(), termios.TCSADRAIN, old_term)
				except Exception:
					pass
		return sample

	TOL = 120
	targets = [
		("Still (center/start)", 2048, 2048, 512),
		("Trigger max", None, None, 3584),
	]
	results = []
	all_ok = True
	for label, tx, ty, tt in targets:
		s = wait_enter(label)
		if s is None:
			print("[ERR] No data collected, terminating")
			return 6
		_, x, y, _, trig = s
		if tx is not None:
			ok_x, msg_x = qc_check_value(f"{label}/X", x, tx, TOL); results.append(msg_x); all_ok &= ok_x
		if ty is not None:
			ok_y, msg_y = qc_check_value(f"{label}/Y", y, ty, TOL); results.append(msg_y); all_ok &= ok_y
		if tt is not None:
			ok_t, msg_t = qc_check_value(f"{label}/TRIG", trig, tt, TOL); results.append(msg_t); all_ok &= ok_t

	# Append: rotation 6-second extreme range QC (does not replace pose QC)
	print("Rotation QC: continuously rotate joystick for ~6 seconds to detect output extreme range.")
	t0 = time.time()
	qc_min_x, qc_max_x = 0xFFFF, 0
	qc_min_y, qc_max_y = 0xFFFF, 0
	while time.time() - t0 < 6.0:
		st = read_state(ser, addr, timeout=0.08)
		if st is not None:
			_, x, y, _, _ = st
			if x < qc_min_x: qc_min_x = x
			if x > qc_max_x: qc_max_x = x
			if y < qc_min_y: qc_min_y = y
			if y > qc_max_y: qc_max_y = y
		time.sleep(0.01)
	# Append extreme range QC results
	ok1, msg1 = qc_check_value("X Left Max/X", qc_max_x, 3848, TOL); results.append(msg1); all_ok &= ok1
	ok2, msg2 = qc_check_value("X Right Min/X", qc_min_x, 248, TOL);  results.append(msg2); all_ok &= ok2
	ok3, msg3 = qc_check_value("Y Up Max/Y", qc_max_y, 3848, TOL); results.append(msg3); all_ok &= ok3
	ok4, msg4 = qc_check_value("Y Down Min/Y", qc_min_y, 248, TOL);  results.append(msg4); all_ok &= ok4

	print("\n[Smart] QC Results")
	for line in results:
		print("  - " + line)
	print("\nFinal result: " + ("PASS" if all_ok else "FAIL"))
	beep(2)
	return 0 if all_ok else 7


def run_smart_calib_guarded(ser: serial.Serial, addr: int):
	try:
		return run_smart_calib(ser, addr)
	except KeyboardInterrupt:
		print("\n[Smart] Interrupted (Ctrl+C), attempting to re-enable calibration output to avoid prolonged shutdown...")
		ok = False
		try:
			acks = write_register(ser, addr, REG_ADDR_CALIB_OUTPUT_ENABLE, bytes([1]), timeout=0.3)
			ok = (addr == ADDR_BROADCAST and len(acks) > 0) or (addr in acks)
		except Exception:
			ok = False
		if ok:
			print("[Smart] Successfully re-enabled calibration output")
		else:
			print("[ERR] Could not re-enable calibration output, please check and enable manually")
		return 1
def cmd_poll(args):
	port = args.port or detect_default_port()
	if not port:
		print("No serial port found, use --port to specify, e.g. /dev/tty.usbserial-xxxx")
		return 1
	dev_id = args.id & 0x0F
	baud = args.baud
	interval = max(0.02, args.interval)
	print(f"[INFO] Opening {port} @ {baud}, polling device ID={dev_id}")
	with serial.Serial(port=port, baudrate=baud, timeout=0) as ser:
		try:
			while True:
				result = read_state(ser, dev_id, timeout=0.08)
				if result is not None:
					_, x, y, btn, trig = result
					print(f"X={x:4d}  Y={y:4d}  TRIG={trig:4d}  BTN=0x{btn:02X}", end="\r", flush=True)
				else:
					print("(No data)                                     ", end="\r", flush=True)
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
		"jx_center": REG_ADDR_READ_JX_CENTER,
		"jx_max": REG_ADDR_READ_JX_MAX,
		"jx_min": REG_ADDR_READ_JX_MIN,
		"jy_center": REG_ADDR_READ_JY_CENTER,
		"jy_max": REG_ADDR_READ_JY_MAX,
		"jy_min": REG_ADDR_READ_JY_MIN,
		"trig_start": REG_ADDR_READ_TRIG_START,
		"trig_max": REG_ADDR_READ_TRIG_MAX,
		"calib_on": REG_ADDR_CALIB_OUTPUT_ENABLE,
		"state": None,
	}
	if args.reg not in reg_map:
		print("Unsupported register")
		return 2
	reg = reg_map[args.reg]
	baud = args.baud
	with serial.Serial(port=port, baudrate=baud, timeout=0) as ser:
		if reg is None:
			res = read_state(ser, addr, timeout=0.2)
			if res is None:
				print("[ERR] No response")
				return 2
			raddr, x, y, btn, trig = res
			print(f"[RESP] from id={raddr}: X={x} Y={y} BTN=0x{btn:02X} TRIG={trig}")
			return 0
		else:
			res = read_register(ser, addr, reg, timeout=0.25)
			if not res:
				print("[ERR] No response")
				return 2
			for (raddr, data) in res:
				if reg == REG_ADDR_VERSION and len(data) >= 4:
					ver = (data[0] << 24) | (data[1] << 16) | (data[2] << 8) | data[3]
					print(f"[RESP] from id={raddr}: version=0x{ver:08X}")
				elif reg == REG_ADDR_DEVICE_ID and len(data) >= 1:
					print(f"[RESP] from id={raddr}: device_id={data[0] & 0x0F}")
				elif reg == REG_ADDR_CALIB_OUTPUT_ENABLE and len(data) >= 1:
					print(f"[RESP] from id={raddr}: calib_output={'ON' if (data[0]&1) else 'OFF'}")
				elif len(data) >= 2:
					val = (data[0] << 8) | data[1]
					print(f"[RESP] from id={raddr}: {args.reg}={val}")
				else:
					print(f"[RESP] from id={raddr}: raw={data.hex()}")
	return 0


def cmd_write(args):
	port = args.port or detect_default_port()
	if not port:
		print("No serial port found, use --port to specify")
		return 1
	addr = ADDR_BROADCAST if args.broadcast else (args.id & 0x0F)
	baud = args.baud
	reg_map = {
		"calib_on": REG_ADDR_CALIB_OUTPUT_ENABLE,
		"x_center_here": REG_ADDR_SET_JX_CENTER_CURRENT,
		"x_max_here": REG_ADDR_SET_JX_MAX_CURRENT,
		"x_min_here": REG_ADDR_SET_JX_MIN_CURRENT,
		"y_center_here": REG_ADDR_SET_JY_CENTER_CURRENT,
		"y_max_here": REG_ADDR_SET_JY_MAX_CURRENT,
		"y_min_here": REG_ADDR_SET_JY_MIN_CURRENT,
		"trig_start_here": REG_ADDR_SET_TRIG_START_CURRENT,
		"trig_max_here": REG_ADDR_SET_TRIG_MAX_CURRENT,
	}
	if args.reg not in reg_map:
		print("Unsupported write register")
		return 2
	reg = reg_map[args.reg]
	with serial.Serial(port=port, baudrate=baud, timeout=0) as ser:
		if reg == REG_ADDR_CALIB_OUTPUT_ENABLE:
			if args.value is None:
				print("Need --value 0/1")
				return 2
			v = 1 if str(args.value).strip() not in ("0", "off", "OFF") else 0
			acks = write_register(ser, addr, reg, bytes([v]), timeout=0.3)
		else:
			acks = write_register(ser, addr, reg, b"", timeout=0.3)
		if not acks:
			print("[ERR] No write response received")
			return 3
		if addr == ADDR_BROADCAST:
			ids = ", ".join(str(a) for a in sorted(set(acks)))
			print(f"[OK] Broadcast write responded devices: {ids}")
		else:
			print(f"[OK] Device {addr} write confirmed")
	return 0


def cmd_factory(args):
	port = args.port or detect_default_port()
	if not port:
		print("No serial port found, use --port to specify, e.g. /dev/tty.usbserial-xxxx")
		return 1
	addr = args.id & 0x0F
	baud = args.baud
	with serial.Serial(port=port, baudrate=baud, timeout=0) as ser:
		return run_factory(ser, addr)


def cmd_calib_joystick(args):
	port = args.port or detect_default_port()
	if not port:
		print("No serial port found, use --port to specify, e.g. /dev/tty.usbserial-xxxx")
		return 1
	addr = args.id & 0x0F
	baud = args.baud
	with serial.Serial(port=port, baudrate=baud, timeout=0) as ser:
		return run_calib_joystick(ser, addr)


def cmd_calib_trigger(args):
	port = args.port or detect_default_port()
	if not port:
		print("No serial port found, use --port to specify, e.g. /dev/tty.usbserial-xxxx")
		return 1
	addr = args.id & 0x0F
	baud = args.baud
	with serial.Serial(port=port, baudrate=baud, timeout=0) as ser:
		return run_calib_trigger(ser, addr)


def choose_port_interactively(default_baud: int) -> Tuple[Optional[str], int]:
	ports = list_all_ports()
	print("Available serial ports:")
	if not ports:
		print("  (none)\nPlease insert device or enter serial port path manually.")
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
			print("Exited")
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

	current_id = 9  # Default matches firmware
	polling = False
	poll_interval = 0.05
	print("\nInteractive mode. Shortcuts:")
	print("  0) Smart calibration (default/recommended, Enter to enter)")
	print("  1) Toggle polling on/off")
	print("  2) Set current device ID")
	print("  3) Read calibration registers & switch")
	print("  4) Set calibration output switch (0/1)")
	print("  5) Factory mode (full calibration + QC)")
	print("  6) Calibrate joystick only")
	print("  7) Calibrate trigger only")
	print("  8) Read firmware version")
	print("  a) Set current position as X/Y center, TRIGGER start (step by step)")
	print("  m) Set current position as X/Y/TRIGGER extreme (step by step)")
	print("  p) Select serial port/baud rate")
	print("  q) Quit")

	old_term = None
	quit_all = False
	try:
		while True:
			if polling:
				# Set terminal to cbreak when entering polling, support instant key detection
				if old_term is None:
					try:
						old_term = termios.tcgetattr(sys.stdin.fileno())
						tty.setcbreak(sys.stdin.fileno())
						print("\n[Polling] Press 1 to stop polling, press q to quit.", flush=True)
					except Exception:
						old_term = None

				result = read_state(ser, current_id, timeout=0.08)
				if result is not None:
					rid, x, y, btn, trig = result
					label_id = current_id
					print(f"[ID={label_id}] X={x:4d}  Y={y:4d}  TRIG={trig:4d}  BTN=0x{btn:02X}", end="\r", flush=True)
				else:
					print(f"[ID={current_id}] (No data)                                     ", end="\r", flush=True)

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
				cmd = input("\nChoose operation (0/1/2/3/4/5/6/7/8/a/m/p/q):").strip().lower()
				if cmd == "":
					cmd = "0"
				if cmd == "q":
					break
				elif cmd == "0":
					run_smart_calib_guarded(ser, current_id)
				elif cmd == "1":
					polling = not polling
					print(f"Polling={'ON' if polling else 'OFF'} (ID={current_id})")
				elif cmd == "2":
					try:
						nid = int(input("Enter new device ID (0~15):").strip(), 0) & 0x0F
						current_id = nid
						print(f"[OK] Switched target ID={current_id}")
					except Exception as e:
						print(f"[ERR] {e}")
				elif cmd == "3":
					# Read key calibration registers
					def read_u16(reg, name):
						res = read_register(ser, current_id, reg, timeout=0.2)
						if not res: print(f"  {name}: (No response)"); return
						_, data = res[0]
						if len(data) >= 2:
							val = (data[0] << 8) | data[1]
							print(f"  {name}: {val}")
						elif len(data) == 1:
							print(f"  {name}: {data[0]}")
						else:
							print(f"  {name}: raw={data.hex()}")
					print("[READ] Calibration registers:")
					read_u16(REG_ADDR_READ_JX_CENTER, "jx_center")
					read_u16(REG_ADDR_READ_JX_MAX, "jx_max")
					read_u16(REG_ADDR_READ_JX_MIN, "jx_min")
					read_u16(REG_ADDR_READ_JY_CENTER, "jy_center")
					read_u16(REG_ADDR_READ_JY_MAX, "jy_max")
					read_u16(REG_ADDR_READ_JY_MIN, "jy_min")
					read_u16(REG_ADDR_READ_TRIG_START, "trig_start")
					read_u16(REG_ADDR_READ_TRIG_MAX, "trig_max")
					res = read_register(ser, current_id, REG_ADDR_CALIB_OUTPUT_ENABLE, timeout=0.2)
					if res and len(res[0][1]) >= 1:
						print(f"  calib_on: {res[0][1][0] & 1}")
				elif cmd == "4":
					try:
						v = input("Set calibration output (0/1):").strip()
						vb = 1 if v not in ("0", "off", "OFF") else 0
						acks = write_register(ser, current_id, REG_ADDR_CALIB_OUTPUT_ENABLE, bytes([vb]), timeout=0.3)
						print("[OK]" if ((current_id in acks) or (len(acks) > 0)) else "[ERR] No response")
					except Exception as e:
						print(f"[ERR] {e}")
				elif cmd == "5":
					run_factory(ser, current_id)
				elif cmd == "6":
					run_calib_joystick(ser, current_id)
				elif cmd == "7":
					run_calib_trigger(ser, current_id)
				elif cmd == "8":
					# Read firmware version
					try:
						res = read_register(ser, current_id, REG_ADDR_VERSION, timeout=0.25)
						if not res:
							print("[ERR] Failed to read version: no response")
						else:
							raddr, data = res[0]
							if len(data) >= 4:
								ver = (data[0] << 24) | (data[1] << 16) | (data[2] << 8) | data[3]
								print(f"[RESP] from id={raddr}: version=0x{ver:08X}")
							else:
								print(f"[RESP] from id={raddr}: raw={data.hex()}")
					except Exception as e:
						print(f"[ERR] Exception reading version: {e}")
				elif cmd == "a":
					prompt_live_and_commit(ser, current_id, "Keep still -> set X center", REG_ADDR_SET_JX_CENTER_CURRENT)
					prompt_live_and_commit(ser, current_id, "Keep still -> set Y center", REG_ADDR_SET_JY_CENTER_CURRENT)
					prompt_live_and_commit(ser, current_id, "Keep still -> set TRIGGER start", REG_ADDR_SET_TRIG_START_CURRENT)
				elif cmd == "m":
					prompt_live_and_commit(ser, current_id, "Push to X max (left)", REG_ADDR_SET_JX_MAX_CURRENT)
					prompt_live_and_commit(ser, current_id, "Push to X min (right)", REG_ADDR_SET_JX_MIN_CURRENT)
					prompt_live_and_commit(ser, current_id, "Push to Y max (up)", REG_ADDR_SET_JY_MAX_CURRENT)
					prompt_live_and_commit(ser, current_id, "Push to Y min (down)", REG_ADDR_SET_JY_MIN_CURRENT)
					prompt_live_and_commit(ser, current_id, "Squeeze trigger to max", REG_ADDR_SET_TRIG_MAX_CURRENT)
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
				else:
					print("Unknown operation")
	finally:
		try:
			if old_term is not None:
				try:
					termios.tcsetattr(sys.stdin.fileno(), termios.TCSADRAIN, old_term)
				except Exception:
					pass
			ser.close()
		except Exception:
			pass
	return 0


def build_parser() -> argparse.ArgumentParser:
	p = argparse.ArgumentParser(description="Handler RS485 Communication & Calibration Tool")
	p.add_argument("--port", help="Serial port device path, e.g. /dev/tty.usbserial-xxxx")
	p.add_argument("--baud", type=int, default=2000000, help="Baud rate, default 2000000")

	sub = p.add_subparsers(dest="cmd")
	common = argparse.ArgumentParser(add_help=False)
	common.add_argument("--port", help="Serial port device path, e.g. /dev/tty.usbserial-xxxx")
	common.add_argument("--baud", type=int, help="Baud rate (overrides global)")

	sp_smart = sub.add_parser("smart", parents=[common], help="Smart calibration: auto-sample extremes & center, write and QC")
	sp_smart.add_argument("--id", type=int, required=True, help="Device ID (0~15)")
	sp_smart.set_defaults(func=cmd_factory if False else (lambda args: (lambda: (  # hack to avoid reordering
		(lambda port_baud: (lambda port, baud: (  # inline open and call
			(lambda ser: (run_smart_calib_guarded(ser, args.id & 0x0F) if ser else 1))(serial.Serial(port=port, baudrate=baud, timeout=0) if port else None)
		))(*port_baud)
	))( (args.port or detect_default_port(), args.baud or 2000000) )
	)() ) )  # keeps simple without duplicating too much code

	sp_poll = sub.add_parser("poll", parents=[common], help="Continuously read status by device ID (X/Y/Trigger/Buttons)")
	sp_poll.add_argument("--id", type=int, required=True, help="Device ID (0~15)")
	sp_poll.add_argument("--interval", type=float, default=0.05, help="Read interval in seconds, default 0.05s")
	sp_poll.set_defaults(func=cmd_poll)

	sp_read = sub.add_parser("read", parents=[common], help="Read registers or state")
	sp_read.add_argument("--id", type=int, help="Device ID (0~15), uses broadcast if omitted and --broadcast is set")
	sp_read.add_argument("--broadcast", action="store_true", help="Use broadcast address 0 to read")
	sp_read.add_argument("--reg", choices=[
		"version","id",
		"jx_center","jx_max","jx_min",
		"jy_center","jy_max","jy_min",
		"trig_start","trig_max",
		"calib_on","state"
	], required=True, help="Register or state")
	sp_read.set_defaults(func=cmd_read)

	sp_write = sub.add_parser("write", parents=[common], help="Write register (supports action type and calibration switch)")
	sp_write.add_argument("--id", type=int, required=True, help="Device ID (0~15)")
	sp_write.add_argument("--reg", choices=[
		"calib_on",
		"x_center_here","x_max_here","x_min_here",
		"y_center_here","y_max_here","y_min_here",
		"trig_start_here","trig_max_here"
	], required=True, help="Register")
	sp_write.add_argument("--value", help="Only needed for calib_on: 0/1")
	sp_write.set_defaults(func=cmd_write)

	sp_factory = sub.add_parser("factory", parents=[common], help="Factory mode: full calibration with QC")
	sp_factory.add_argument("--id", type=int, required=True, help="Device ID (0~15)")
	sp_factory.set_defaults(func=cmd_factory)

	sp_cal_j = sub.add_parser("calib_joystick", parents=[common], help="Calibrate joystick only")
	sp_cal_j.add_argument("--id", type=int, required=True, help="Device ID (0~15)")
	sp_cal_j.set_defaults(func=cmd_calib_joystick)

	sp_cal_t = sub.add_parser("calib_trigger", parents=[common], help="Calibrate trigger only")
	sp_cal_t.add_argument("--id", type=int, required=True, help="Device ID (0~15)")
	sp_cal_t.set_defaults(func=cmd_calib_trigger)

	sp_ui = sub.add_parser("ui", parents=[common], help="Interactive panel: polling, calibration, register read/write")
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


