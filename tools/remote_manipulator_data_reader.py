#!/usr/bin/env python3
"""
Remote Manipulator Data Reader

A utility for acquiring and logging sensor data from a remote manipulator
or exoskeleton device via network socket. Supports real-time monitoring
and data recording for offline analysis.
"""

import argparse
import socket
import struct
import sys
import time
from typing import Optional, Tuple


def parse_command_line_arguments() -> argparse.Namespace:
    """Parse and validate command-line arguments."""
    parser = argparse.ArgumentParser(
        prog="remote_manipulator_data_reader",
        description=(
            "Acquire real-time telemetry data from a remote manipulator. "
            "Connects via TCP/UDP and supports continuous data logging."
        ),
        epilog="Example: python %(prog)s --host 192.168.1.10 --port 8080 --output session.csv"
    )
    
    parser.add_argument(
        "--host",
        type=str,
        default="192.168.1.10",
        help="IPv4 address of the remote manipulator controller (default: 192.168.1.10)"
    )
    parser.add_argument(
        "--port",
        type=int,
        default=8080,
        help="Network port for the data stream (default: 8080)"
    )
    parser.add_argument(
        "--protocol",
        type=str,
        choices=["tcp", "udp"],
        default="tcp",
        help="Transport protocol: tcp (stream) or udp (datagram) (default: tcp)"
    )
    parser.add_argument(
        "--timeout",
        type=float,
        default=10.0,
        help="Socket timeout in seconds (default: 10.0)"
    )
    parser.add_argument(
        "--output",
        "-o",
        type=str,
        default=None,
        help="Path to output CSV file for recorded telemetry (optional)"
    )
    parser.add_argument(
        "--rate",
        type=int,
        default=100,
        help="Expected data publishing rate in Hz for display synchronization (default: 100)"
    )
    
    return parser.parse_args()


def initialize_communication_socket(protocol: str, timeout: float) -> socket.socket:
    """Initialize a network socket using the specified protocol."""
    if protocol.lower() == "tcp":
        sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    else:
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    
    sock.settimeout(timeout)
    return sock


def establish_connection(sock: socket.socket, host: str, port: int) -> None:
    """Connect to the remote manipulator controller."""
    address = (host, port)
    protocol_name = "TCP" if sock.type == socket.SOCK_STREAM else "UDP"
    
    print(f"[INFO] Initiating {protocol_name} connection to {host}:{port} ...")
    try:
        if sock.type == socket.SOCK_STREAM:
            sock.connect(address)
        print("[INFO] Connection established. Waiting for data stream...")
    except socket.error as err:
        print(f"[ERROR] Unable to connect to the manipulator: {err}")
        sys.exit(1)


def receive_raw_data(sock: socket.socket, protocol: str, buffer_size: int = 2048) -> Optional[bytes]:
    """Receive a raw data packet from the remote device."""
    try:
        if protocol.lower() == "tcp":
            packet = sock.recv(buffer_size)
        else:
            packet, _ = sock.recvfrom(buffer_size)
        return packet if packet else None
    except socket.timeout:
        print("[WARN] Receive timeout occurred. No data received within the expected interval.")
        return None
    except socket.error as err:
        print(f"[ERROR] Network error while receiving data: {err}")
        return None


def decode_telemetry_packet(raw_bytes: bytes) -> Optional[Tuple[float, ...]]:
    """
    Decode a binary telemetry packet into a tuple of floating-point measurements.
    
    Expected packet layout (little-endian, 32-bit floats):
        - 6 joint angles (rad)
        - 3 Cartesian forces (N)
        - 3 Cartesian torques (Nm)
    Total minimum size: 48 bytes (12 floats).
    """
    expected_floats = 12
    expected_bytes = expected_floats * 4
    
    if len(raw_bytes) < expected_bytes:
        print(f"[WARN] Incomplete packet received. Expected {expected_bytes} bytes, got {len(raw_bytes)}.")
        return None
    
    try:
        fmt = f"<{expected_floats}f"
        measurements = struct.unpack(fmt, raw_bytes[:expected_bytes])
        return measurements
    except struct.error as err:
        print(f"[ERROR] Failed to parse telemetry packet: {err}")
        return None


def render_live_telemetry(measurements: Tuple[float, ...], elapsed: float) -> None:
    """Render telemetry values to the console in real time."""
    if not measurements:
        return
    
    labels = ["J1", "J2", "J3", "J4", "J5", "J6", "Fx", "Fy", "Fz", "Tx", "Ty", "Tz"]
    display_parts = [f"[{elapsed:>8.3f}s]"]
    
    for label, value in zip(labels, measurements):
        display_parts.append(f"{label}:{value:>8.3f}")
    
    # Use carriage return to overwrite the current line
    line = "  ".join(display_parts)
    print(f"\r{line}", end="", flush=True)


def open_log_file(filepath: str):
    """Open a CSV log file and write the header row."""
    try:
        handle = open(filepath, "w", newline="")
        # CSV header: timestamp followed by measurement labels
        header = "timestamp,joint1,joint2,joint3,joint4,joint5,joint6,force_x,force_y,force_z,torque_x,torque_y,torque_z\n"
        handle.write(header)
        print(f"[INFO] Telemetry will be recorded to: {filepath}")
        return handle
    except OSError as err:
        print(f"[ERROR] Cannot open log file '{filepath}': {err}")
        sys.exit(1)


def write_telemetry_record(file_handle, measurements: Tuple[float, ...], timestamp: float) -> None:
    """Persist a single telemetry record to the CSV log."""
    if file_handle is None or not measurements:
        return
    
    values_str = ",".join(f"{v:.6f}" for v in measurements)
    record = f"{timestamp:.6f},{values_str}\n"
    file_handle.write(record)
    file_handle.flush()


def main() -> None:
    """Entry point for the Remote Manipulator Data Reader."""
    args = parse_command_line_arguments()
    
    # Initialize network socket
    data_socket = initialize_communication_socket(args.protocol, args.timeout)
    establish_connection(data_socket, args.host, args.port)
    
    # Prepare optional logging output
    log_handle = None
    if args.output:
        log_handle = open_log_file(args.output)
    
    print("[INFO] Starting acquisition loop. Press Ctrl+C to terminate.\n")
    start_time = time.perf_counter()
    
    try:
        while True:
            loop_start = time.perf_counter()
            elapsed = loop_start - start_time
            
            raw_packet = receive_raw_data(data_socket, args.protocol)
            if raw_packet is not None:
                telemetry = decode_telemetry_packet(raw_packet)
                if telemetry is not None:
                    render_live_telemetry(telemetry, elapsed)
                    write_telemetry_record(log_handle, telemetry, elapsed)
            
            # Simple adaptive sleep to avoid busy-waiting
            elapsed_loop = time.perf_counter() - loop_start
            sleep_interval = max(0.0, (1.0 / args.rate) - elapsed_loop)
            if sleep_interval > 0:
                time.sleep(sleep_interval)
                
    except KeyboardInterrupt:
        print("\n[INFO] Acquisition terminated by user.")
    finally:
        data_socket.close()
        if log_handle:
            log_handle.close()
            print(f"[INFO] Telemetry log saved to {args.output}")
        print("[INFO] Resources released. Exiting.")


if __name__ == "__main__":
    main()
