#!/usr/bin/env python3
import argparse
import collections
import fcntl
import os
import select
import struct
import termios
import time

import matplotlib.animation as animation
import matplotlib.pyplot as plt


HEADER = 0xA5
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


def signed_u16_be(frame, offset):
    value = (frame[offset] << 8) | frame[offset + 1]
    return value - 0x10000 if value >= 0x8000 else value


def parse_frame(frame):
    checksum = sum(frame[:-1]) & 0xFF
    if checksum != frame[-1]:
        return None

    acc_raw = [signed_u16_be(frame, DATA_OFFSET + i * 2) for i in range(3)]
    gyro_raw = [signed_u16_be(frame, DATA_OFFSET + 6 + i * 2) for i in range(3)]
    mag_raw = [signed_u16_be(frame, DATA_OFFSET + 12 + i * 2) for i in range(3)]

    acc_g = [v * 16.0 / 32767.0 for v in acc_raw]
    gyro_dps = [v * 2000.0 / 32767.0 for v in gyro_raw]
    mag_g = [v * 8.0 / 32767.0 for v in mag_raw]
    acc_norm = sum(v * v for v in acc_g) ** 0.5
    return acc_g, gyro_dps, mag_g, acc_norm


def frames_from_buffer(buffer):
    while len(buffer) >= 3:
        header = buffer.find(bytes([HEADER]))
        if header < 0:
            buffer.clear()
            return
        if header:
            del buffer[:header]
        if len(buffer) < 3:
            return

        frame_len = buffer[1] + 2
        if frame_len < 4 or frame_len > 128:
            del buffer[0]
            continue
        if len(buffer) < frame_len:
            return

        frame = bytes(buffer[:frame_len])
        del buffer[:frame_len]
        yield frame


def append_sample(series, t, sample):
    acc, gyro, mag, acc_norm = sample
    series["t"].append(t)
    for name, values in (("acc", acc), ("gyro", gyro), ("mag", mag)):
        for axis, value in zip("xyz", values):
            series[f"{name}_{axis}"].append(value)
    series["acc_norm"].append(acc_norm)


def main():
    parser = argparse.ArgumentParser(description="Realtime plot for A5 IMU serial frames.")
    parser.add_argument("device", nargs="?", default="/dev/ttyACM0")
    parser.add_argument("-b", "--baud", type=int, default=460800, choices=sorted(BAUDS))
    parser.add_argument("--seconds", type=float, default=10.0, help="Visible time window.")
    parser.add_argument("--max-read", type=int, default=200, help="Max frames consumed per redraw.")
    args = parser.parse_args()

    fd = os.open(args.device, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    configure_serial(fd, args.baud)
    set_modem_lines(fd)

    max_points = max(int(args.seconds * 1200), 1000)
    keys = ["t", "acc_x", "acc_y", "acc_z", "gyro_x", "gyro_y", "gyro_z", "mag_x", "mag_y", "mag_z", "acc_norm"]
    series = {key: collections.deque(maxlen=max_points) for key in keys}
    buffer = bytearray()
    start = time.monotonic()

    fig, axes = plt.subplots(3, 1, sharex=True, figsize=(11, 8))
    fig.canvas.manager.set_window_title("IMU realtime plot")

    line_defs = [
        (axes[0], "acc_x", "acc x"),
        (axes[0], "acc_y", "acc y"),
        (axes[0], "acc_z", "acc z"),
        (axes[1], "gyro_x", "gyro x"),
        (axes[1], "gyro_y", "gyro y"),
        (axes[1], "gyro_z", "gyro z"),
        (axes[2], "mag_x", "mag x"),
        (axes[2], "mag_y", "mag y"),
        (axes[2], "mag_z", "mag z"),
    ]
    lines = {}
    for ax, key, label in line_defs:
        (line,) = ax.plot([], [], label=label, linewidth=1.2)
        lines[key] = line

    axes[0].set_ylabel("g")
    axes[1].set_ylabel("deg/s")
    axes[2].set_ylabel("G")
    axes[2].set_xlabel("time (s)")
    for ax in axes:
        ax.grid(True, alpha=0.3)
        ax.legend(loc="upper right", ncol=4 if ax is axes[0] else 3, fontsize=8)

    axes[0].axhline(1.0, color="0.3", linestyle="--", linewidth=0.8)
    axes[0].axhline(-1.0, color="0.3", linestyle="--", linewidth=0.8)

    def update(_):
        frames_read = 0
        while frames_read < args.max_read:
            readable, _, _ = select.select([fd], [], [], 0)
            if not readable:
                break
            data = os.read(fd, 8192)
            if not data:
                break
            buffer.extend(data)
            for frame in frames_from_buffer(buffer):
                sample = parse_frame(frame)
                if sample is None:
                    continue
                append_sample(series, time.monotonic() - start, sample)
                frames_read += 1
                if frames_read >= args.max_read:
                    break

        if not series["t"]:
            return list(lines.values())

        t_values = list(series["t"])
        for key, line in lines.items():
            line.set_data(t_values, list(series[key]))

        xmax = t_values[-1]
        xmin = max(0.0, xmax - args.seconds)
        axes[2].set_xlim(xmin, max(args.seconds, xmax))
        for ax in axes:
            ax.relim()
            ax.autoscale_view(scalex=False, scaley=True)
        return list(lines.values())

    try:
        ani = animation.FuncAnimation(fig, update, interval=30, blit=False, cache_frame_data=False)
        plt.tight_layout()
        plt.show()
    finally:
        os.close(fd)


if __name__ == "__main__":
    main()
