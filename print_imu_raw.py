#!/usr/bin/env python3
import argparse
import os
import select
import sys
import termios
import time
import fcntl
import struct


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


def set_modem_lines(fd, dtr=True, rts=True):
    status = struct.unpack("I", fcntl.ioctl(fd, TIOCMGET, struct.pack("I", 0)))[0]
    if dtr:
        status |= TIOCM_DTR
    else:
        status &= ~TIOCM_DTR
    if rts:
        status |= TIOCM_RTS
    else:
        status &= ~TIOCM_RTS
    fcntl.ioctl(fd, TIOCMSET, struct.pack("I", status))


def read_once(fd, seconds):
    end = time.monotonic() + seconds
    chunks = []
    while time.monotonic() < end:
        readable, _, _ = select.select([fd], [], [], 0.2)
        if readable:
            data = os.read(fd, 4096)
            if data:
                chunks.append(data)
    return b"".join(chunks)


def main():
    parser = argparse.ArgumentParser(description="Print raw IMU serial data.")
    parser.add_argument("device", nargs="?", default="/dev/ttyACM0")
    parser.add_argument("-b", "--baud", type=int, default=115200, choices=sorted(BAUDS))
    parser.add_argument("--scan", action="store_true", help="Try all supported baud rates briefly.")
    parser.add_argument("--text", action="store_true", help="Print bytes as text instead of hex.")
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

    set_modem_lines(fd, dtr=True, rts=True)

    if args.scan:
        print(f"scanning {args.device}; Ctrl-C to stop", flush=True)
        try:
            for baud in sorted(BAUDS):
                configure_serial(fd, baud)
                set_modem_lines(fd, dtr=True, rts=True)
                data = read_once(fd, 2.0)
                if data:
                    print(f"{baud}: {len(data)} bytes")
                    print(" ".join(f"{byte:02x}" for byte in data[:256]), flush=True)
                else:
                    print(f"{baud}: no data", flush=True)
        finally:
            os.close(fd)
        return 0

    configure_serial(fd, args.baud)
    set_modem_lines(fd, dtr=True, rts=True)
    print(f"reading {args.device} at {args.baud} baud; Ctrl-C to stop", flush=True)

    try:
        while True:
            readable, _, _ = select.select([fd], [], [], 1.0)
            if not readable:
                print(f"{time.strftime('%H:%M:%S')} no data", flush=True)
                continue

            data = os.read(fd, 4096)
            if not data:
                continue

            if args.text:
                print(data.decode("utf-8", errors="replace"), end="", flush=True)
            else:
                print(" ".join(f"{byte:02x}" for byte in data), flush=True)
    except KeyboardInterrupt:
        print("\nstopped")
    finally:
        os.close(fd)

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
