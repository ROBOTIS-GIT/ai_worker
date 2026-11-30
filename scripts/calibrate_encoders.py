#!/usr/bin/env python3
"""Center AI Worker A3 hand encoders at their current pose."""

import argparse
from statistics import median
import sys
import time

DEFAULT_PORT = "/dev/ttyACM0"
BAUD_RATE = 1_000_000
LEFT_ENCODER_IDS = (
    141, 142, 143, 144, 146, 147, 148, 149, 151, 152,
    153, 154, 156, 157, 158, 159, 161, 162, 163, 164,
)
RIGHT_ENCODER_IDS = (
    111, 112, 113, 114, 116, 117, 118, 119, 121, 122,
    123, 124, 126, 127, 128, 129, 131, 132, 133, 134,
)
ENCODER_IDS_BY_HAND = {
    "left": LEFT_ENCODER_IDS,
    "right": RIGHT_ENCODER_IDS,
    "both": LEFT_ENCODER_IDS + RIGHT_ENCODER_IDS,
}
MODEL_NUMBER = 240  # ROBOTIS MRE16-S14-T
DRIVE_MODE = 10
HOMING_OFFSET = 20
STATUS_RETURN_LEVEL = 34
PRESENT_POSITION = 44
COUNTS_PER_TURN = 1 << 14
TARGET = COUNTS_PER_TURN // 2
DEGREES_PER_COUNT = 360 / COUNTS_PER_TURN


def check_packet(packet, sensor_id, operation, result, error=0):
    if result != 0:
        detail = packet.getTxRxResult(result)
    elif error:
        detail = packet.getRxPacketError(error)
    else:
        return
    raise RuntimeError(f"ID {sensor_id} {operation}: {detail}")


def read_register(packet, port, sensor_id, address, size):
    read = packet.read1ByteTxRx if size == 1 else packet.read4ByteTxRx
    value, result, error = read(port, sensor_id, address)
    check_packet(packet, sensor_id, f"read address {address}", result, error)
    if size == 4 and value >= 1 << 31:
        value -= 1 << 32
    return value


def read_position(packet, port, sensor_id):
    samples = []
    for _ in range(5):
        samples.append(read_register(packet, port, sensor_id, PRESENT_POSITION, 4))
        time.sleep(0.01)
    return median(samples)


def write_offset(packet, port, sensor_id, offset, return_level):
    if not -(1 << 31) <= offset < 1 << 31:
        raise RuntimeError(f"ID {sensor_id} offset {offset} exceeds signed 32-bit range")
    value = offset & 0xFFFFFFFF
    if return_level == 2:
        result, error = packet.write4ByteTxRx(port, sensor_id, HOMING_OFFSET, value)
        check_packet(packet, sensor_id, "write homing offset", result, error)
    else:
        result = packet.write4ByteTxOnly(port, sensor_id, HOMING_OFFSET, value)
        check_packet(packet, sensor_id, "send homing offset", result)
    time.sleep(0.1)
    stored = read_register(packet, port, sensor_id, HOMING_OFFSET, 4)
    if stored != offset:
        raise RuntimeError(f"ID {sensor_id} offset readback was {stored}, expected {offset}")


def calibrate(packet, port, encoder_ids, preview, tolerance_deg):
    tolerance = tolerance_deg / DEGREES_PER_COUNT
    encoders = []
    for sensor_id in encoder_ids:
        model, result, error = packet.ping(port, sensor_id)
        check_packet(packet, sensor_id, "ping", result, error)
        if model != MODEL_NUMBER:
            raise RuntimeError(f"ID {sensor_id} returned model {model}, expected {MODEL_NUMBER}")
        mode = read_register(packet, port, sensor_id, DRIVE_MODE, 1)
        return_level = read_register(packet, port, sensor_id, STATUS_RETURN_LEVEL, 1)
        if return_level not in (1, 2):
            raise RuntimeError(f"ID {sensor_id} has unsupported status return level {return_level}")
        encoders.append((sensor_id, bool(mode & 1), return_level))

    for sensor_id, reversed_mode, return_level in encoders:
        original = read_register(packet, port, sensor_id, HOMING_OFFSET, 4)
        before = read_position(packet, port, sensor_id)
        correction = TARGET - before
        direction = "reverse" if reversed_mode else "normal"
        if abs(correction) <= tolerance:
            print(f"ID {sensor_id} {direction}: {before} counts "
                  f"({before * DEGREES_PER_COUNT:.2f}°), already within tolerance", flush=True)
            continue

        change = -correction if reversed_mode else correction
        proposed = original + change
        print(f"ID {sensor_id} {direction}: {before} counts "
              f"({before * DEGREES_PER_COUNT:.2f}°), offset {original} -> {proposed}", flush=True)
        if preview:
            continue

        write_offset(packet, port, sensor_id, proposed, return_level)
        after = read_position(packet, port, sensor_id)
        # Some firmware may add the offset after reversing position. Retry only
        # when the measured response matches that convention, even across rollover.
        opposite_error = (after - (before - correction) + TARGET) % COUNTS_PER_TURN - TARGET
        if (reversed_mode and abs(after - TARGET) > tolerance
                and abs(opposite_error) <= tolerance):
            proposed = original - change
            print(f"ID {sensor_id}: measured opposite offset response, "
                  f"trying offset {proposed}", flush=True)
            write_offset(packet, port, sensor_id, proposed, return_level)
            after = read_position(packet, port, sensor_id)

        error_deg = (after - TARGET) * DEGREES_PER_COUNT
        if abs(after - TARGET) > tolerance:
            write_offset(packet, port, sensor_id, original, return_level)
            raise RuntimeError(f"ID {sensor_id} read {after} counts ({error_deg:+.2f}° "
                               f"from target). Restored offset {original} and stopped.")
        print(f"ID {sensor_id} verified: {after} counts "
              f"({after * DEGREES_PER_COUNT:.2f}°, error {error_deg:+.2f}°)", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", "--port-name", default=DEFAULT_PORT,
                        help="Serial device for the encoders (default: %(default)s)")
    parser.add_argument("--hand", choices=ENCODER_IDS_BY_HAND, default="left",
                        help="Hand(s) on the connected bus (default: %(default)s)")
    parser.add_argument("--preview", action="store_true", help="Read and show proposed offsets only")
    parser.add_argument("--tolerance-deg", type=float, default=0.5,
                        help="Allowed error in degrees (default: %(default)s)")
    args = parser.parse_args()
    if not 0 < args.tolerance_deg < 180:
        parser.error("--tolerance-deg must be between 0 and 180")
    encoder_ids = ENCODER_IDS_BY_HAND[args.hand]

    try:
        from dynamixel_sdk import PacketHandler, PortHandler
    except ImportError:
        parser.exit(1, "Install the SDK with python3 -m pip install dynamixel-sdk\n")

    port = PortHandler(args.port)
    packet = PacketHandler(2.0)
    try:
        if not port.setBaudRate(BAUD_RATE):
            raise RuntimeError(f"Could not open {args.port} at {BAUD_RATE} baud")
        calibrate(packet, port, encoder_ids, args.preview, args.tolerance_deg)
    except (RuntimeError, OSError) as exc:
        print(f"Calibration stopped: {exc}", file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        print("Calibration interrupted. Check the last reported encoder.", file=sys.stderr)
        return 130
    finally:
        if port.is_open:
            port.closePort()
    if args.preview:
        print("Preview complete. Run without --preview to apply and verify.")
    else:
        print(f"All {len(encoder_ids)} encoders are within ±{args.tolerance_deg:g}° of 180°.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
