#!/usr/bin/env python3
"""Send synthetic radar target frames to QGroundControl over UDP.

The wire format matches src/RadarBridge.cc in this repository. Altitude is
above ground level (AGL), and velocity uses NED axes (north, east, down).
"""

import argparse
import math
import os
import socket
import struct
import time


HEADER_MARKER = b"\xC5\xCE\xC2"
HEADER_SIZE = 19
TARGET_SIZE = 50
CRC_SIZE = 2
EARTH_RADIUS_M = 6_378_137.0


def crc16(data: bytes, mode: str) -> int:
    if mode == "none":
        return 0

    crc = 0xFFFF

    if mode == "modbus":
        for value in data:
            crc ^= value
            for _ in range(8):
                crc = ((crc >> 1) ^ 0xA001) if (crc & 1) else (crc >> 1)
        return crc & 0xFFFF

    if mode in ("ccitt", "ccitt-false"):
        for value in data:
            crc ^= value << 8
            for _ in range(8):
                crc = ((crc << 1) ^ 0x1021) if (crc & 0x8000) else (crc << 1)
                crc &= 0xFFFF
        return crc

    if mode == "x25":
        for value in data:
            crc ^= value
            for _ in range(8):
                crc = ((crc >> 1) ^ 0x8408) if (crc & 1) else (crc >> 1)
        return crc & 0xFFFF

    raise ValueError(f"unsupported CRC mode: {mode}")


def build_frame(sequence: int, target_id: int, latitude: float, longitude: float,
                altitude_agl_m: float, vx_m_s: float, vy_m_s: float,
                vz_m_s: float, delete: bool, crc_mode: str) -> bytes:
    frame_length = HEADER_SIZE + TARGET_SIZE + CRC_SIZE
    timestamp_ms = int(time.time() * 1000)
    header = struct.pack(
        "<BBBBB3sQHB",
        0xFD,
        0x10,
        sequence & 0xFF,
        0x01,
        0x01,
        HEADER_MARKER,
        timestamp_ms,
        frame_length,
        1,
    )

    speed_m_s = math.sqrt(vx_m_s * vx_m_s + vy_m_s * vy_m_s + vz_m_s * vz_m_s)
    target = struct.pack(
        "<iiiHHf12xfBBfff",
        round(longitude * 1e7),
        round(latitude * 1e7),
        round(altitude_agl_m * 1000.0),
        target_id,
        1 if delete else 0,
        speed_m_s,
        altitude_agl_m,
        0x20,
        0x22,
        vx_m_s,
        vy_m_s,
        vz_m_s,
    )

    body = header + target
    return body + struct.pack("<H", crc16(body, crc_mode))


def moved_coordinate(latitude: float, longitude: float, north_m: float, east_m: float) -> tuple[float, float]:
    latitude_out = latitude + math.degrees(north_m / EARTH_RADIUS_M)
    longitude_scale = max(math.cos(math.radians(latitude)), 1e-6)
    longitude_out = longitude + math.degrees(east_m / (EARTH_RADIUS_M * longitude_scale))
    return latitude_out, longitude_out


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Send simulated radar frames to QGC over UDP")
    parser.add_argument("--host", default="127.0.0.1", help="QGC computer IP")
    parser.add_argument("--port", type=int, default=int(os.getenv("QGC_RADAR_PORT", "50000")))
    parser.add_argument("--crc", choices=("none", "modbus", "ccitt", "ccitt-false", "x25"),
                        default=os.getenv("QGC_RADAR_CRC", "x25").lower())
    parser.add_argument("--id", type=int, default=1, dest="target_id")
    parser.add_argument("--lat", type=float, default=47.397742)
    parser.add_argument("--lon", type=float, default=8.545594)
    parser.add_argument("--alt", type=float, default=10.0, help="Target AGL altitude in metres")
    parser.add_argument("--vx", type=float, default=0.0, help="North velocity in m/s")
    parser.add_argument("--vy", type=float, default=2.0, help="East velocity in m/s")
    parser.add_argument("--vz", type=float, default=0.0, help="Down velocity in m/s")
    parser.add_argument("--hz", type=float, default=10.0)
    parser.add_argument("--duration", type=float, default=0.0, help="Seconds; 0 sends until Ctrl+C")
    parser.add_argument("--once", action="store_true", help="Send exactly one active frame")
    parser.add_argument("--delete-on-exit", action="store_true", help="Send a delete frame before exiting")
    parser.add_argument("--hex", action="store_true", help="Print every transmitted frame")
    return parser.parse_args()


def validate_args(args: argparse.Namespace) -> None:
    if not 1 <= args.port <= 65535:
        raise SystemExit("--port must be in 1..65535")
    if not 1 <= args.target_id <= 65535:
        raise SystemExit("--id must be in 1..65535")
    if not -90.0 <= args.lat <= 90.0 or not -180.0 <= args.lon <= 180.0:
        raise SystemExit("invalid latitude or longitude")
    if args.alt < 0.0:
        raise SystemExit("--alt is AGL and must not be negative")
    if args.hz <= 0.0 or args.hz > 100.0:
        raise SystemExit("--hz must be in (0, 100]")
    if args.duration < 0.0:
        raise SystemExit("--duration must not be negative")


def main() -> int:
    args = parse_args()
    validate_args(args)
    destination = (args.host, args.port)
    period_s = 1.0 / args.hz
    start = time.monotonic()
    next_send = start
    sequence = 0
    last_position = (args.lat, args.lon)

    print(f"Sending radar target {args.target_id} to {args.host}:{args.port}, "
          f"CRC={args.crc}, rate={args.hz:g} Hz, altitude={args.alt:g} m AGL")
    print("WARNING: QGC may forward this target to a connected aircraft. Use simulation or a no-prop bench setup.")

    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as udp_socket:
        try:
            while True:
                elapsed = time.monotonic() - start
                north_m = args.vx * elapsed
                east_m = args.vy * elapsed
                latitude, longitude = moved_coordinate(args.lat, args.lon, north_m, east_m)
                last_position = (latitude, longitude)
                frame = build_frame(sequence, args.target_id, latitude, longitude, args.alt,
                                    args.vx, args.vy, args.vz, False, args.crc)
                udp_socket.sendto(frame, destination)

                if args.hex:
                    print(frame.hex(" "))
                elif sequence % max(round(args.hz), 1) == 0:
                    print(f"seq={sequence:3d} lat={latitude:.7f} lon={longitude:.7f} bytes={len(frame)}")

                sequence = (sequence + 1) & 0xFF
                if args.once or (args.duration > 0.0 and elapsed >= args.duration):
                    break

                next_send += period_s
                time.sleep(max(0.0, next_send - time.monotonic()))
        except KeyboardInterrupt:
            print("Stopped by user")
        finally:
            if args.delete_on_exit:
                frame = build_frame(sequence, args.target_id, last_position[0], last_position[1], args.alt,
                                    0.0, 0.0, 0.0, True, args.crc)
                udp_socket.sendto(frame, destination)
                print(f"Sent delete frame for target {args.target_id}")

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
