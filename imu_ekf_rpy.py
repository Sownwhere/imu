#!/usr/bin/env python3
import argparse
import fcntl
import math
import os
import select
import struct
import termios
import time

import numpy as np
from ahrs.common.orientation import am2q, q2rpy
from ahrs.filters import EKF


HEADER = 0xA5
DATA_OFFSET = 4
G0 = 9.80665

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


def parse_frame(frame, gyro_scale):
    if len(frame) < 30 or frame[0] != HEADER:
        return None
    if (sum(frame[:-1]) & 0xFF) != frame[-1]:
        return None

    acc_raw = np.array([signed_u16_be(frame, DATA_OFFSET + i * 2) for i in range(3)], dtype=float)
    gyr_raw = np.array([signed_u16_be(frame, DATA_OFFSET + 6 + i * 2) for i in range(3)], dtype=float)
    mag_raw = np.array([signed_u16_be(frame, DATA_OFFSET + 12 + i * 2) for i in range(3)], dtype=float)

    acc_ms2 = acc_raw * 16.0 / 32767.0 * G0
    gyr_rads = np.deg2rad(gyr_raw * gyro_scale / 32767.0)
    mag = mag_raw * 8.0 / 32767.0
    return acc_ms2, gyr_rads, mag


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


def wrap_angle_deg(angle):
    return (angle + 180.0) % 360.0 - 180.0


def main():
    parser = argparse.ArgumentParser(description="Estimate realtime RPY from 9-axis IMU using ahrs EKF.")
    parser.add_argument("device", nargs="?", default="/dev/ttyACM0")
    parser.add_argument("-b", "--baud", type=int, default=460800, choices=sorted(BAUDS))
    parser.add_argument("--freq", type=float, default=1000.0, help="Nominal IMU report frequency in Hz.")
    parser.add_argument("--print-rate", type=float, default=20.0, help="Terminal print rate in Hz.")
    parser.add_argument("--frame", choices=["NED", "ENU"], default="NED", help="AHRS navigation frame.")
    parser.add_argument("--gyro-scale", type=float, default=2000.0, help="Gyroscope full scale in deg/s.")
    parser.add_argument("--settle", type=int, default=500, help="Samples to use for EKF settling before printing.")
    parser.add_argument("--calib-samples", type=int, default=400, help="Stationary samples used to estimate gyro bias at startup.")
    parser.add_argument("--wall-dt", action="store_true", help="Use wall-clock time instead of nominal IMU period.")
    args = parser.parse_args()

    fd = os.open(args.device, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    configure_serial(fd, args.baud)
    set_modem_lines(fd)

    ekf = EKF(frequency=args.freq, frame=args.frame, mag=np.zeros(3))
    q = None
    gyro_bias = np.zeros(3)
    calib_acc = []
    calib_gyr = []
    calib_mag = []
    calibrated = args.calib_samples <= 0
    last_sample_time = None
    last_print_time = 0.0
    sample_count = 0
    bad_count = 0
    buffer = bytearray()

    print(
        f"reading {args.device} at {args.baud} baud; EKF frame={args.frame}; keep IMU still during startup calibration; Ctrl-C to stop",
        flush=True,
    )

    try:
        while True:
            readable, _, _ = select.select([fd], [], [], 1.0)
            if not readable:
                print(f"{time.strftime('%H:%M:%S')} no data samples={sample_count} bad={bad_count}", flush=True)
                continue

            data = os.read(fd, 8192)
            if not data:
                continue
            buffer.extend(data)

            for frame in frames_from_buffer(buffer):
                sample = parse_frame(frame, args.gyro_scale)
                if sample is None:
                    bad_count += 1
                    continue

                acc, gyr, mag = sample
                now = time.monotonic()

                if not calibrated:
                    calib_acc.append(acc)
                    calib_gyr.append(gyr)
                    calib_mag.append(mag)
                    sample_count += 1
                    if len(calib_gyr) >= args.calib_samples:
                        gyro_bias = np.mean(calib_gyr, axis=0)
                        acc0 = np.mean(calib_acc, axis=0)
                        mag0 = np.mean(calib_mag, axis=0)
                        q = am2q(acc0, mag0, frame=args.frame)
                        last_sample_time = now
                        calibrated = True
                        print(
                            "gyro bias calibrated [deg/s]: "
                            f"{np.rad2deg(gyro_bias[0]):.4f}, {np.rad2deg(gyro_bias[1]):.4f}, {np.rad2deg(gyro_bias[2]):.4f}",
                            flush=True,
                        )
                    continue

                gyr = gyr - gyro_bias

                if q is None:
                    q = am2q(acc, mag, frame=args.frame)
                    continue

                dt = 1.0 / args.freq
                if args.wall_dt:
                    dt = now - last_sample_time if last_sample_time is not None else dt
                    if dt <= 0.0 or dt > 0.1:
                        dt = 1.0 / args.freq
                last_sample_time = now

                q = ekf.update(q, gyr=gyr, acc=acc, mag=mag, dt=dt)
                sample_count += 1

                if sample_count < args.settle:
                    continue

                if now - last_print_time < 1.0 / args.print_rate:
                    continue

                roll, pitch, yaw = q2rpy(q, in_deg=True)
                roll = wrap_angle_deg(float(roll))
                pitch = wrap_angle_deg(float(pitch))
                yaw = wrap_angle_deg(float(yaw))
                last_print_time = now

                print(
                    f"sample:{sample_count}\tRPY[deg]: "
                    f"roll={roll:8.3f}\tpitch={pitch:8.3f}\tyaw={yaw:8.3f}\t"
                    f"dt={dt * 1000.0:6.3f}ms\tbad={bad_count}",
                    flush=True,
                )
    except KeyboardInterrupt:
        print(f"\nstopped samples={sample_count} bad={bad_count}")
    finally:
        os.close(fd)


if __name__ == "__main__":
    main()
