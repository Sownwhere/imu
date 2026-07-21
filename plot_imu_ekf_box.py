#!/usr/bin/env python3
import argparse
import fcntl
import os
import select
import struct
import termios
import time

import matplotlib.animation as animation
import matplotlib.pyplot as plt
import numpy as np
from ahrs.common.quaternion import Quaternion
from ahrs.common.orientation import acc2q, am2q, q2rpy
from ahrs.filters import EKF
from mpl_toolkits.mplot3d.art3d import Poly3DCollection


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


def quat_to_matrix(q):
    w, x, y, z = q / np.linalg.norm(q)
    return np.array(
        [
            [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
            [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
            [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)],
        ]
    )


def box_geometry():
    length, width, height = 2.2, 1.2, 0.35
    x = length / 2.0
    y = width / 2.0
    z = height / 2.0
    vertices = np.array(
        [
            [-x, -y, -z],
            [x, -y, -z],
            [x, y, -z],
            [-x, y, -z],
            [-x, -y, z],
            [x, -y, z],
            [x, y, z],
            [-x, y, z],
        ]
    )
    faces = [
        [0, 1, 2, 3],
        [4, 5, 6, 7],
        [0, 1, 5, 4],
        [2, 3, 7, 6],
        [1, 2, 6, 5],
        [0, 3, 7, 4],
    ]
    return vertices, faces


def faces_from_vertices(vertices, faces):
    return [[vertices[index] for index in face] for face in faces]


def wrap_angle_deg(angle):
    return (angle + 180.0) % 360.0 - 180.0


def valid_vector(vector, minimum_norm=1e-9):
    return np.all(np.isfinite(vector)) and np.linalg.norm(vector) > minimum_norm


def valid_quaternion(q):
    return q is not None and np.all(np.isfinite(q)) and np.isclose(np.linalg.norm(q), 1.0)


def main():
    parser = argparse.ArgumentParser(description="3D box visualization from A5 9-axis IMU EKF RPY.")
    parser.add_argument("device", nargs="?", default="/dev/ttyACM0")
    parser.add_argument("-b", "--baud", type=int, default=460800, choices=sorted(BAUDS))
    parser.add_argument("--freq", type=float, default=200.0)
    parser.add_argument("--frame", choices=["NED", "ENU"], default="NED")
    parser.add_argument("--gyro-scale", type=float, default=2000.0)
    parser.add_argument("--calib-samples", type=int, default=400)
    parser.add_argument("--settle", type=int, default=1200)
    parser.add_argument("--max-read", type=int, default=300)
    parser.add_argument("--var-gyr", type=float, default=0.09, help="EKF gyro process variance.")
    parser.add_argument("--var-acc-static", type=float, default=0.02, help="EKF accel measurement variance near 1g.")
    parser.add_argument("--var-acc-dynamic", type=float, default=1.0, help="EKF accel measurement variance away from 1g.")
    parser.add_argument("--var-mag", type=float, default=0.9, help="EKF magnetometer measurement variance.")
    parser.add_argument("--acc-gate", type=float, default=0.6, help="m/s^2 gate around 9.80665 for static accel trust.")
    args = parser.parse_args()

    fd = os.open(args.device, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    configure_serial(fd, args.baud)
    set_modem_lines(fd)

    ekf = None
    q = None
    gyro_bias = np.zeros(3)
    calib_acc = []
    calib_gyr = []
    calib_mag = []
    calibrated = args.calib_samples <= 0
    settled = False
    buffer = bytearray()
    sample_count = 0
    ekf_count = 0
    bad_count = 0
    fps_count = 0
    fps_value = 0.0
    fps_t0 = time.monotonic()
    use_mag = None

    base_vertices, face_indices = box_geometry()
    initial_faces = faces_from_vertices(base_vertices, face_indices)

    fig = plt.figure(figsize=(9, 7))
    fig.canvas.manager.set_window_title("IMU 3D RPY Box")
    ax = fig.add_subplot(111, projection="3d")
    ax.set_box_aspect((1, 1, 1))
    ax.set_xlim(-2, 2)
    ax.set_ylim(-2, 2)
    ax.set_zlim(-2, 2)
    ax.set_xlabel("X")
    ax.set_ylabel("Y")
    ax.set_zlabel("Z")
    ax.view_init(elev=24, azim=-55)

    box = Poly3DCollection(initial_faces, alpha=0.82, linewidths=1.0, edgecolors="#20242a")
    box.set_facecolor(["#4c78a8", "#72b7b2", "#f58518", "#54a24b", "#e45756", "#b279a2"])
    ax.add_collection3d(box)

    axis_lines = {
        "x": ax.plot([0, 1.6], [0, 0], [0, 0], color="#d62728", linewidth=2.2, label="body X")[0],
        "y": ax.plot([0, 0], [0, 1.6], [0, 0], color="#2ca02c", linewidth=2.2, label="body Y")[0],
        "z": ax.plot([0, 0], [0, 0], [0, 1.6], color="#1f77b4", linewidth=2.2, label="body Z")[0],
    }
    ax.legend(loc="lower left", fontsize=8)
    status = ax.text2D(
        0.02,
        0.98,
        "",
        transform=ax.transAxes,
        fontsize=10,
        va="top",
        bbox={"facecolor": "white", "alpha": 0.82, "edgecolor": "0.75", "pad": 4},
    )

    def set_line_3d(line, end):
        line.set_data_3d([0.0, end[0]], [0.0, end[1]], [0.0, end[2]])

    def update(_):
        nonlocal ekf, q, gyro_bias, calibrated, settled, sample_count, ekf_count
        nonlocal bad_count, fps_count, fps_value, fps_t0
        nonlocal use_mag

        frames_read = 0
        latest_q = None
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
                        use_mag = valid_vector(mag0)
                        if use_mag:
                            q = am2q(acc0, mag0, frame=args.frame)
                        else:
                            q = acc2q(acc0)
                        if not valid_quaternion(q):
                            q = None
                            continue

                        ekf = EKF(
                            frequency=args.freq,
                            frame=args.frame,
                            mag=np.zeros(3) if use_mag else None,
                            var_gyr=args.var_gyr,
                            var_acc=args.var_acc_static,
                            var_mag=args.var_mag,
                            P=np.identity(4) * 0.25,
                        )
                        if use_mag:
                            body_to_nav = Quaternion(q).to_DCM()
                            ekf.m_ref = body_to_nav @ (mag0 / np.linalg.norm(mag0))
                            ekf.m_ref /= np.linalg.norm(ekf.m_ref)
                        calibrated = True
                    if frames_read >= args.max_read:
                        break
                    continue

                gyr = gyr - gyro_bias
                if q is None:
                    if valid_vector(mag):
                        q = am2q(acc, mag, frame=args.frame)
                    else:
                        q = acc2q(acc)
                    if not valid_quaternion(q):
                        q = None
                    continue

                acc_norm = np.linalg.norm(acc)
                var_acc = args.var_acc_static if abs(acc_norm - G0) < args.acc_gate else args.var_acc_dynamic
                ekf.noises = [args.var_gyr, var_acc, args.var_mag]
                ekf.g_noise, ekf.a_noise, ekf.m_noise = ekf.noises

                if use_mag and valid_vector(mag):
                    q = ekf.update(q, gyr=gyr, acc=acc, mag=mag, dt=1.0 / args.freq)
                else:
                    q = ekf.update(q, gyr=gyr, acc=acc, dt=1.0 / args.freq)
                latest_q = q
                sample_count += 1
                ekf_count += 1
                fps_count += 1
                frames_read += 1

                if now - fps_t0 >= 1.0:
                    fps_value = fps_count / (now - fps_t0)
                    fps_count = 0
                    fps_t0 = now

                if ekf_count >= args.settle:
                    settled = True

                if frames_read >= args.max_read:
                    break

        if latest_q is not None and settled:
            rotation = quat_to_matrix(latest_q)
            vertices = base_vertices @ rotation.T
            box.set_verts(faces_from_vertices(vertices, face_indices))
            set_line_3d(axis_lines["x"], rotation[:, 0] * 1.6)
            set_line_3d(axis_lines["y"], rotation[:, 1] * 1.6)
            set_line_3d(axis_lines["z"], rotation[:, 2] * 1.6)
            roll, pitch, yaw = q2rpy(latest_q, in_deg=True)
            state = "tracking"
            rpy_text = (
                f"roll {wrap_angle_deg(float(roll)):7.2f} deg   "
                f"pitch {wrap_angle_deg(float(pitch)):7.2f} deg   "
                f"yaw {wrap_angle_deg(float(yaw)):7.2f} deg"
            )
        else:
            state = "calibrating gyro" if not calibrated else "warming up EKF"
            rpy_text = "keep IMU still"

        status.set_text(
            f"{state} | fps {fps_value:5.1f} | nominal {args.freq:.0f} Hz | "
            f"samples {sample_count} | bad {bad_count}\n{rpy_text}"
        )
        return [box, status, *axis_lines.values()]

    try:
        ani = animation.FuncAnimation(fig, update, interval=30, blit=False, cache_frame_data=False)
        fig._imu_box_animation = ani
        plt.tight_layout()
        plt.show()
    finally:
        os.close(fd)


if __name__ == "__main__":
    main()
