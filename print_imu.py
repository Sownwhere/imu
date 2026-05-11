#!/usr/bin/env python3
import argparse
import fcntl
import os
import select
import struct
import sys
import termios
import time


HEADER = 0xA5
DEFAULT_FRAME_PAYLOAD_LEN = 0x1C
DATA_OFFSET = 4

BAUDS = {
    9600: termios.B9600,
    19200: termios.B19200,
    38400: termios.B38400,
    57600: termios.B57600,
    115200: termios.B115200,
    230400: termios.B230400,
    460800: termios.B460800,
    500000: termios.B500000,
    921600: termios.B921600,
}

TIOCMGET = 0x5415
TIOCMSET = 0x5418
TIOCM_DTR = 0x002
TIOCM_RTS = 0x004


def configure_serial(fd, baud):
    attrs = termios.tcgetattr(fd)
    attrs[0] = 0
    attrs[1] = 0
    attrs[2] = termios.CLOCAL | termios.CREAD | termios.CS8
    attrs[3] = 0
    attrs[4] = BAUDS[baud]
    attrs[5] = BAUDS[baud]
    attrs[6][termios.VMIN] = 0
    attrs[6][termios.VTIME] = 0
    termios.tcsetattr(fd, termios.TCSANOW, attrs)
    termios.tcflush(fd, termios.TCIOFLUSH)


def set_modem_lines(fd):
    status = struct.unpack("I", fcntl.ioctl(fd, TIOCMGET, struct.pack("I", 0)))[0]
    status |= TIOCM_DTR | TIOCM_RTS
    fcntl.ioctl(fd, TIOCMSET, struct.pack("I", status))


def signed_u16_be(data, offset):
    value = (data[offset] << 8) | data[offset + 1]
    if value >= 0x8000:
        value -= 0x10000
    return value


def parse_frame(frame):
    if frame[0] != HEADER:
        raise ValueError("bad header")

    payload_len = frame[1]
    expected_len = payload_len + 2
    if len(frame) != expected_len:
        raise ValueError(f"bad frame length: {len(frame)} != {expected_len}")

    checksum = sum(frame[:-1]) & 0xFF
    if checksum != frame[-1]:
        raise ValueError(f"bad checksum: {checksum:02X} != {frame[-1]:02X}")

    device_id = frame[2]
    command = frame[3]

    acc_raw = (
        signed_u16_be(frame, DATA_OFFSET),
        signed_u16_be(frame, DATA_OFFSET + 2),
        signed_u16_be(frame, DATA_OFFSET + 4),
    )
    gyro_raw = (
        signed_u16_be(frame, DATA_OFFSET + 6),
        signed_u16_be(frame, DATA_OFFSET + 8),
        signed_u16_be(frame, DATA_OFFSET + 10),
    )
    mag_raw = (
        signed_u16_be(frame, DATA_OFFSET + 12),
        signed_u16_be(frame, DATA_OFFSET + 14),
        signed_u16_be(frame, DATA_OFFSET + 16),
    )

    acc = tuple(value * 16.0 / 32767.0 for value in acc_raw)
    gyro = tuple(value * 2000.0 / 32767.0 for value in gyro_raw)
    mag = tuple(value * 8.0 / 32767.0 for value in mag_raw)

    pitch_raw = signed_u16_be(frame, DATA_OFFSET + 18)
    roll_raw = signed_u16_be(frame, DATA_OFFSET + 20)
    yaw_raw = signed_u16_be(frame, DATA_OFFSET + 22)
    status = frame[DATA_OFFSET + 24]

    return {
        "device_id": device_id,
        "command": command,
        "reserved": frame[4],
        "acc_raw": acc_raw,
        "gyro_raw": gyro_raw,
        "mag_raw": mag_raw,
        "acc": acc,
        "gyro": gyro,
        "mag": mag,
        "pitch_raw": pitch_raw,
        "roll_raw": roll_raw,
        "yaw_raw": yaw_raw,
        "mpu_error": status >> 4,
        "mmc_error": status & 0x0F,
    }


def frames_from_buffer(buffer):
    while True:
        header = buffer.find(bytes([HEADER]))
        if header < 0:
            buffer.clear()
            return
        if header:
            del buffer[:header]
        if len(buffer) < 3:
            return

        frame_len = buffer[1] + 3
        if len(buffer) < frame_len:
            return

        frame = bytes(buffer[:frame_len])
        del buffer[:frame_len]
        yield frame


def format_row(seq, sample):
    acc = sample["acc"]
    gyro = sample["gyro"]
    mag = sample["mag"]
    return (
        f"{seq:8d} "
        f"acc[g]=({acc[0]: .4f},{acc[1]: .4f},{acc[2]: .4f}) "
        f"gyro[dps]=({gyro[0]: .2f},{gyro[1]: .2f},{gyro[2]: .2f}) "
        f"mag[G]=({mag[0]: .4f},{mag[1]: .4f},{mag[2]: .4f}) "
        f"err=mpu:{sample['mpu_error']} mmc:{sample['mmc_error']}"
    )


def scan_bauds(fd):
    print("baud scan: each baud is sampled for 2 seconds", flush=True)
    for baud in sorted(BAUDS):
        configure_serial(fd, baud)
        set_modem_lines(fd)
        buffer = bytearray()
        valid = 0
        bad = 0
        a5_count = 0
        end = time.monotonic() + 2.0
        while time.monotonic() < end:
            readable, _, _ = select.select([fd], [], [], 0.2)
            if not readable:
                continue
            data = os.read(fd, 8192)
            a5_count += data.count(bytes([HEADER]))
            buffer.extend(data)
            for frame in frames_from_buffer(buffer):
                try:
                    parse_frame(frame)
                    valid += 1
                except ValueError:
                    bad += 1
        print(f"{baud:6d}: valid={valid:5d} bad={bad:5d} a5_bytes={a5_count:5d}", flush=True)


def main():
    parser = argparse.ArgumentParser(description="Parse and print A5 IMU serial frames.")
    parser.add_argument("device", nargs="?", default="/dev/ttyACM0")
    parser.add_argument("-b", "--baud", type=int, default=115200, choices=sorted(BAUDS))
    parser.add_argument("--scan", action="store_true", help="Scan baud rates and count valid A5 frames.")
    parser.add_argument("--every", type=int, default=20, help="Print one line every N valid frames.")
    parser.add_argument("--raw", action="store_true", help="Also print raw signed integer values.")
    args = parser.parse_args()

    try:
        fd = os.open(args.device, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    except PermissionError:
        print(f"permission denied: {args.device}", file=sys.stderr)
        print(f"run: sudo chmod 777 {args.device}", file=sys.stderr)
        return 1
    except OSError as exc:
        print(f"open failed: {args.device}: {exc}", file=sys.stderr)
        return 1

    configure_serial(fd, args.baud)
    set_modem_lines(fd)

    if args.scan:
        try:
            scan_bauds(fd)
        finally:
            os.close(fd)
        return 0

    print(f"reading IMU {args.device} at {args.baud} baud; Ctrl-C to stop", flush=True)

    buffer = bytearray()
    valid = 0
    bad = 0
    last_report = time.monotonic()

    try:
        while True:
            readable, _, _ = select.select([fd], [], [], 1.0)
            if not readable:
                print(f"{time.strftime('%H:%M:%S')} no data valid={valid} bad={bad}", flush=True)
                continue

            data = os.read(fd, 8192)
            if not data:
                continue
            buffer.extend(data)

            for frame in frames_from_buffer(buffer):
                try:
                    sample = parse_frame(frame)
                except ValueError:
                    bad += 1
                    continue

                valid += 1
                if valid % max(args.every, 1) != 0:
                    continue

                print(format_row(valid, sample), flush=True)
                if args.raw:
                    print(
                        f"         raw acc={sample['acc_raw']} gyro={sample['gyro_raw']} "
                        f"mag={sample['mag_raw']} euler_raw=({sample['pitch_raw']},"
                        f"{sample['roll_raw']},{sample['yaw_raw']})",
                        flush=True,
                    )

                now = time.monotonic()
                if now - last_report >= 5.0:
                    last_report = now
                    print(f"         frames valid={valid} bad={bad}", flush=True)
    except KeyboardInterrupt:
        print(f"\nstopped valid={valid} bad={bad}")
    finally:
        os.close(fd)

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
