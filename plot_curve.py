#!/usr/bin/env python3
"""
Live curve-following visualizer for ev.ino.

Reads serial lines:  POS,time_ms,actualX,actualY,heading,curveX,curveY,targetHdg,t,crossTrack

Plots:
  - Top: ideal curve (grey), actual path (blue), curve target dot (green), robot dot (red)
  - Bottom left: cross-track error vs time
  - Bottom right: heading error (target - actual) vs time

Usage:
    python3 plot_curve.py [PORT] [BAUD]

    PORT defaults to first /dev/cu.usbmodem* (Teensy on macOS)
    BAUD defaults to 115200

    Press 'c' to clear, 'q' or close window to quit.
"""

import sys
import glob
import math
import numpy as np
import serial
import matplotlib.pyplot as plt
from collections import deque

# ---- Reproduce the ideal curve for overlay ----

TOTAL_DIST = 7000.0   # mm (7 m)
C = 609.6              # mm (2 ft)
R = 304.8              # mm (1 ft)
D = 850.0              # mm (0.85 m)
K = math.pi / 6.0     # 30 deg

sinK = math.sin(K)
cosK = math.cos(K)
B = (D - 2 * R * (1 - cosK)) / sinK
A = (TOTAL_DIST - (4 * R * sinK + 2 * B * cosK + C)) / 2.0

T1 = A
T2 = T1 + R * K
T3 = T2 + B
T4 = T3 + R * K
T5 = T4 + C
T6 = T5 + R * K
T7 = T6 + B
T8 = T7 + R * K
T9 = T8 + A

P = R * sinK + B * cosK
Q = R * (1 - cosK) + B * sinK
H = D
X5 = P + R * sinK + C


def ideal_curve(t):
    x = np.zeros_like(t, dtype=float)
    y = np.zeros_like(t, dtype=float)

    m = t <= T1
    x[m] = t[m]

    m = (t > T1) & (t <= T2)
    u = (t[m] - T1) / R
    x[m] = A + R * np.sin(u)
    y[m] = R * (1 - np.cos(u))

    m = (t > T2) & (t <= T3)
    s = t[m] - T2
    x[m] = A + R * sinK + cosK * s
    y[m] = R * (1 - cosK) + sinK * s

    m = (t > T3) & (t <= T4)
    u = (t[m] - T3) / R
    x[m] = A + P + R * sinK - R * np.sin(K - u)
    y[m] = Q + R * (np.cos(K - u) - cosK)

    m = (t > T4) & (t <= T5)
    x[m] = A + P + R * sinK + (t[m] - T4)
    y[m] = H

    m = (t > T5) & (t <= T6)
    u = (t[m] - T5) / R
    x[m] = A + X5 + R * np.sin(u)
    y[m] = H - R * (1 - np.cos(u))

    m = (t > T6) & (t <= T7)
    s = t[m] - T6
    x[m] = A + X5 + R * sinK + cosK * s
    y[m] = H - R * (1 - cosK) - sinK * s

    m = (t > T7) & (t <= T8)
    u = (t[m] - T7) / R
    x[m] = A + X5 + P + R * sinK - R * np.sin(K - u)
    y[m] = R * (1 - np.cos(K - u))

    m = (t > T8) & (t <= T9)
    x[m] = A + X5 + P + R * sinK + (t[m] - T8)
    y[m] = 0.0

    return x, y


def find_teensy_port():
    for pattern in ["/dev/cu.usbmodem*", "/dev/ttyACM*"]:
        candidates = glob.glob(pattern)
        if candidates:
            return candidates[0]
    return None


def main():
    port = sys.argv[1] if len(sys.argv) > 1 else find_teensy_port()
    baud = int(sys.argv[2]) if len(sys.argv) > 2 else 115200

    if port is None:
        print("No serial port found. Usage: python3 plot_curve.py /dev/cu.usbmodem12345")
        sys.exit(1)

    print(f"Connecting to {port} @ {baud}...")
    ser = serial.Serial(port, baud, timeout=0.05)
    print(f"Connected. Ideal curve: T9={T9:.1f}mm, speed={T9/15:.1f}mm/s")
    print("Waiting for POS data...")

    # Pre-compute ideal curve
    t_ideal = np.linspace(0, T9, 2000)
    ix, iy = ideal_curve(t_ideal)

    # Data buffers
    N = 5000
    times = deque(maxlen=N)       # seconds
    act_x = deque(maxlen=N)
    act_y = deque(maxlen=N)
    crv_x = deque(maxlen=N)
    crv_y = deque(maxlen=N)
    cross_track = deque(maxlen=N)
    hdg_err = deque(maxlen=N)     # targetHdg - currentHeading

    # Plot setup
    plt.ion()
    fig = plt.figure(figsize=(14, 9))
    ax_path = fig.add_axes([0.05, 0.38, 0.9, 0.58])
    ax_ct = fig.add_axes([0.05, 0.05, 0.42, 0.28])
    ax_he = fig.add_axes([0.55, 0.05, 0.42, 0.28])

    # Path plot
    ax_path.plot(ix, iy, color='#cccccc', linewidth=6, label='Ideal curve', zorder=1)
    actual_line, = ax_path.plot([], [], 'b-', linewidth=2, label='Actual', zorder=2)
    curve_dot, = ax_path.plot([], [], 'go', markersize=8, label='Curve target', zorder=3)
    robot_dot, = ax_path.plot([], [], 'ro', markersize=8, label='Robot', zorder=4)
    heading_arrow = ax_path.annotate("", xy=(0, 0), xytext=(0, 0),
                                      arrowprops=dict(arrowstyle="->", color="red", lw=2))
    ax_path.set_aspect('equal')
    ax_path.set_xlabel('X (mm)')
    ax_path.set_ylabel('Y (mm)')
    ax_path.set_title('Curve Following')
    ax_path.legend(loc='upper left', fontsize=9)
    ax_path.grid(True, alpha=0.3)
    margin = 100
    ax_path.set_xlim(ix.min() - margin, ix.max() + margin)
    ax_path.set_ylim(iy.min() - margin, iy.max() + margin)

    # Cross-track error plot
    ct_line, = ax_ct.plot([], [], 'r-', linewidth=1)
    ax_ct.axhline(0, color='k', linewidth=0.5)
    ax_ct.set_xlabel('Time (s)')
    ax_ct.set_ylabel('Cross-track (mm)')
    ax_ct.set_title('Cross-track Error')
    ax_ct.grid(True, alpha=0.3)

    # Heading error plot
    he_line, = ax_he.plot([], [], 'purple', linewidth=1)
    ax_he.axhline(0, color='k', linewidth=0.5)
    ax_he.set_xlabel('Time (s)')
    ax_he.set_ylabel('Heading error (deg)')
    ax_he.set_title('Heading Error (target - actual)')
    ax_he.grid(True, alpha=0.3)

    last_heading = 0.0

    def on_key(event):
        if event.key == 'c':
            times.clear(); act_x.clear(); act_y.clear()
            crv_x.clear(); crv_y.clear()
            cross_track.clear(); hdg_err.clear()

    fig.canvas.mpl_connect('key_press_event', on_key)

    try:
        while plt.fignum_exists(fig.number):
            lines_read = 0
            while ser.in_waiting > 0 and lines_read < 50:
                try:
                    line = ser.readline().decode('utf-8', errors='ignore').strip()
                except Exception:
                    continue

                if line == 'RESET':
                    print("--- RESET (new run) ---")
                    times.clear(); act_x.clear(); act_y.clear()
                    crv_x.clear(); crv_y.clear()
                    cross_track.clear(); hdg_err.clear()
                    actual_line.set_data([], [])
                    robot_dot.set_data([], [])
                    curve_dot.set_data([], [])
                    ct_line.set_data([], [])
                    he_line.set_data([], [])
                elif line.startswith('POS,'):
                    parts = line.split(',')
                    # POS,time_ms,actualX,actualY,heading,curveX,curveY,targetHdg,t,crossTrack
                    if len(parts) >= 10:
                        try:
                            t_ms = float(parts[1])
                            ax_val = float(parts[2])
                            ay_val = float(parts[3])
                            hdg = float(parts[4])
                            cx_val = float(parts[5])
                            cy_val = float(parts[6])
                            tgt_hdg = float(parts[7])
                            # arc_t = float(parts[8])
                            ct_val = float(parts[9])

                            times.append(t_ms / 1000.0)
                            act_x.append(ax_val)
                            act_y.append(ay_val)
                            crv_x.append(cx_val)
                            crv_y.append(cy_val)
                            cross_track.append(ct_val)
                            last_heading = hdg

                            err = tgt_hdg - hdg
                            while err > 180: err -= 360
                            while err < -180: err += 360
                            hdg_err.append(err)
                        except ValueError:
                            pass
                else:
                    if line:
                        print(line)

                lines_read += 1

            # Update plots
            if len(act_x) > 0:
                actual_line.set_data(list(act_x), list(act_y))
                robot_dot.set_data([act_x[-1]], [act_y[-1]])

                if crv_x[-1] >= 0:
                    curve_dot.set_data([crv_x[-1]], [crv_y[-1]])

                # Heading arrow
                cx, cy = act_x[-1], act_y[-1]
                arrow_len = 50
                hdg_rad = last_heading * math.pi / 180.0
                dx = arrow_len * math.cos(hdg_rad)
                dy = arrow_len * math.sin(hdg_rad)
                heading_arrow.remove()
                heading_arrow = ax_path.annotate(
                    "", xy=(cx + dx, cy + dy), xytext=(cx, cy),
                    arrowprops=dict(arrowstyle="->", color="red", lw=2))

            if len(times) > 0:
                t_list = list(times)
                ct_line.set_data(t_list, list(cross_track))
                ax_ct.set_xlim(t_list[0], t_list[-1] + 0.1)
                max_ct = max(abs(v) for v in cross_track) if cross_track else 5
                ax_ct.set_ylim(-max(max_ct + 2, 5), max(max_ct + 2, 5))

                he_line.set_data(t_list, list(hdg_err))
                ax_he.set_xlim(t_list[0], t_list[-1] + 0.1)
                max_he = max(abs(v) for v in hdg_err) if hdg_err else 5
                ax_he.set_ylim(-max(max_he + 1, 5), max(max_he + 1, 5))

            fig.canvas.draw_idle()
            fig.canvas.flush_events()
            plt.pause(0.05)

    except KeyboardInterrupt:
        pass
    finally:
        ser.close()
        plt.close()
        print("Done.")


if __name__ == '__main__':
    main()
