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
import numpy as np
from ahrs.common.orientation import acc2q, am2q, q2rpy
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


def valid_vector(vector, minimum_norm=1e-9):
    """检查向量是否有效（数值有限且范数大于阈值）"""
    return np.all(np.isfinite(vector)) and np.linalg.norm(vector) > minimum_norm


def init_quaternion(acc, mag, frame, force_mag):
    """根据磁力计是否可用，选择 am2q 或 acc2q 初始化四元数"""
    if force_mag and valid_vector(mag):
        try:
            q = am2q(acc, mag, frame=frame)
            if np.all(np.isfinite(q)) and np.linalg.norm(q) > 1e-12:
                return q / np.linalg.norm(q), True
        except Exception:
            pass
    # 磁力计不可用，仅用加速度计
    try:
        q = acc2q(acc)
        if np.all(np.isfinite(q)) and np.linalg.norm(q) > 1e-12:
            return q / np.linalg.norm(q), False
    except Exception:
        pass
    return None, False


def main():
    parser = argparse.ArgumentParser(description="Realtime EKF RPY plot for A5 9-axis IMU frames.")
    parser.add_argument("device", nargs="?", default="/dev/ttyACM0")
    parser.add_argument("-b", "--baud", type=int, default=460800, choices=sorted(BAUDS))
    parser.add_argument("--freq", type=float, default=200.0, help="Nominal processing frequency used by EKF.")
    parser.add_argument("--seconds", type=float, default=10.0, help="Visible time window.")
    parser.add_argument("--frame", choices=["NED", "ENU"], default="NED")
    parser.add_argument("--gyro-scale", type=float, default=2000.0, help="Gyroscope full scale in deg/s.")
    parser.add_argument("--settle", type=int, default=2000, help="Post-calibration EKF warm-up samples hidden from the plot.")
    parser.add_argument("--calib-samples", type=int, default=400, help="Stationary samples used to estimate gyro bias at startup.")
    parser.add_argument("--max-read", type=int, default=300)
    parser.add_argument(
        "--dt-mode",
        choices=["processed", "nominal", "wall"],
        default="nominal",
        help="EKF dt source: processed fps, nominal 1/freq, or wall-clock processing interval.",
    )
    parser.add_argument("--fixed-dt", action="store_true", help="Compatibility alias for --dt-mode nominal.")
    parser.add_argument("--no-mag", action="store_true", help="Disable magnetometer entirely (ignore mag data).")
    args = parser.parse_args()
    if args.fixed_dt:
        args.dt_mode = "nominal"

    force_mag = not args.no_mag

    fd = os.open(args.device, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    configure_serial(fd, args.baud)
    set_modem_lines(fd)

    ekf = None
    use_mag = None
    q = None
    gyro_bias = np.zeros(3)
    calib_acc = []
    calib_gyr = []
    calib_mag = []
    calibrated = args.calib_samples <= 0
    buffer = bytearray()
    sample_count = 0
    ekf_count = 0
    bad_count = 0
    fps_count = 0
    fps_value = 0.0
    ekf_hz_value = 0.0
    fps_t0 = time.monotonic()
    last_sample_time = None
    start = fps_t0
    plot_started = False

    max_points = max(int(args.seconds * args.freq), 500)
    series = {
        "t": collections.deque(maxlen=max_points),
        "roll": collections.deque(maxlen=max_points),
        "pitch": collections.deque(maxlen=max_points),
        "yaw": collections.deque(maxlen=max_points),
    }

    fig, axes = plt.subplots(3, 1, sharex=True, figsize=(11, 8))
    fig.canvas.manager.set_window_title("IMU EKF RPY")
    lines = {}
    for ax, key in zip(axes, ("roll", "pitch", "yaw")):
        (line,) = ax.plot([], [], label=key, linewidth=1.3)
        lines[key] = line
        ax.set_ylabel(f"{key} (deg)")
        ax.grid(True, alpha=0.3)
        ax.legend(loc="upper right")

    axes[2].set_xlabel("time (s)")
    title = axes[0].set_title("")

    def update(_):
        nonlocal ekf, use_mag, q, sample_count, ekf_count, bad_count, fps_count, fps_value, ekf_hz_value, fps_t0, last_sample_time, gyro_bias, calibrated, start, plot_started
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
                    fps_count += 1
                    frames_read += 1
                    if len(calib_gyr) >= args.calib_samples:
                        gyro_bias = np.mean(calib_gyr, axis=0)
                        acc0 = np.mean(calib_acc, axis=0)
                        mag0 = np.mean(calib_mag, axis=0)

                        # 判断磁力计是否可用
                        use_mag = valid_vector(mag0) and force_mag

                        # 初始化四元数
                        q, _ = init_quaternion(acc0, mag0, args.frame, use_mag)
                        if q is None:
                            calibrated = False
                            calib_acc.clear()
                            calib_gyr.clear()
                            calib_mag.clear()
                            continue

                        # 根据磁力计可用性创建 EKF
                        ekf_kwargs = dict(frequency=args.freq, frame=args.frame)
                        if use_mag:
                            ekf_kwargs["mag"] = np.zeros(3)
                        else:
                            ekf_kwargs["mag"] = None
                        ekf = EKF(**ekf_kwargs)
                        if use_mag:
                            from ahrs.common.quaternion import Quaternion
                            body_to_nav = Quaternion(q).to_DCM()
                            ekf.m_ref = body_to_nav @ (mag0 / np.linalg.norm(mag0))
                            ekf.m_ref /= np.linalg.norm(ekf.m_ref)

                        last_sample_time = now
                        calibrated = True
                    if frames_read >= args.max_read:
                        break
                    continue

                gyr = gyr - gyro_bias
                if q is None:
                    q, _ = init_quaternion(acc, mag, args.frame, use_mag)
                    last_sample_time = now
                    continue

                dt = 1.0 / args.freq
                if args.dt_mode == "processed" and fps_value > 1.0:
                    dt = 1.0 / fps_value
                elif args.dt_mode == "wall":
                    dt = now - last_sample_time if last_sample_time is not None else dt
                    if dt <= 0.0 or dt > 0.1:
                        dt = 1.0 / max(fps_value, 1.0) if fps_value > 1.0 else 1.0 / args.freq
                last_sample_time = now

                # EKF 更新：磁力计不可用时传 None，仅用加速度计修正
                ekf_mag = mag if (use_mag and valid_vector(mag)) else None
                q = ekf.update(q, gyr=gyr, acc=acc, mag=ekf_mag, dt=dt)
                sample_count += 1
                ekf_count += 1
                fps_count += 1
                frames_read += 1

                if now - fps_t0 >= 1.0:
                    fps_value = fps_count / (now - fps_t0)
                    ekf_hz_value = 1.0 / dt if dt > 0.0 else 0.0
                    fps_count = 0
                    fps_t0 = now

                if ekf_count < args.settle:
                    continue

                if not plot_started:
                    for values in series.values():
                        values.clear()
                    start = now
                    plot_started = True

                roll, pitch, yaw = q2rpy(q, in_deg=True)
                series["t"].append(now - start)
                series["roll"].append(wrap_angle_deg(float(roll)))
                series["pitch"].append(wrap_angle_deg(float(pitch)))
                series["yaw"].append(wrap_angle_deg(float(yaw)))

                if frames_read >= args.max_read:
                    break

        mag_status = "mag=ON" if use_mag else "mag=OFF"
        if not series["t"]:
            state = "calibrating gyro..." if not calibrated else "warming up..."
            title.set_text(
                f"EKF RPY | {state} | {mag_status} | dt={args.dt_mode} | nominal {args.freq:.0f} Hz | processed {fps_value:.1f} fps | EKF dt~{ekf_hz_value:.1f} Hz | samples {sample_count} | bad {bad_count}"
            )
            return list(lines.values()) + [title]

        t_values = list(series["t"])
        for key, line in lines.items():
            line.set_data(t_values, list(series[key]))

        xmax = t_values[-1]
        xmin = max(0.0, xmax - args.seconds)
        axes[2].set_xlim(xmin, max(args.seconds, xmax))
        for ax in axes:
            ax.relim()
            ax.autoscale_view(scalex=False, scaley=True)
        title.set_text(
            f"EKF RPY | calibrated | {mag_status} | dt={args.dt_mode} | nominal {args.freq:.0f} Hz | processed {fps_value:.1f} fps | EKF dt~{ekf_hz_value:.1f} Hz | samples {sample_count} | bad {bad_count}"
        )
        return list(lines.values()) + [title]

    try:
        ani = animation.FuncAnimation(fig, update, interval=30, blit=False, cache_frame_data=False)
        fig._imu_animation = ani
        plt.tight_layout()
        plt.show()
    finally:
        os.close(fd)


if __name__ == "__main__":
    main()
