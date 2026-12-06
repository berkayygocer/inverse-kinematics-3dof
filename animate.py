"""Inverse kinematics animation of a 3-DOF robot arm.

Usage:
    python animate.py                  # default: figure-8 path
    python animate.py --path circle    # circle
    python animate.py --path square    # square
    python animate.py --no-gif         # show only, do not save a GIF
"""
import argparse

import numpy as np
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, PillowWriter

from kinematics import L1, L2, L3, inverse_kinematics

# Dark theme matching the portfolio website
BG = "#0f172a"
PANEL = "#1e293b"
TEXT = "#e2e8f0"
MUTED = "#94a3b8"
LINK_COLORS = ["#64748b", "#a78bfa", "#2dd4bf"]   # base, upper arm, forearm
TRAIL = "#f97316"
ANGLE_COLORS = ["#38bdf8", "#a78bfa", "#2dd4bf"]  # θ1, θ2, θ3


# ---------------------------------------------------------------------------
# 1) Kinematics helper
# ---------------------------------------------------------------------------
def joint_positions(theta1, theta2, theta3):
    """Return the 4 key points of the arm: base, shoulder, elbow, end-effector."""
    r_elbow = L2 * np.cos(theta2)
    z_elbow = L1 + L2 * np.sin(theta2)
    r_tip = r_elbow + L3 * np.cos(theta2 + theta3)
    z_tip = z_elbow + L3 * np.sin(theta2 + theta3)
    c, s = np.cos(theta1), np.sin(theta1)
    return np.array([
        [0, 0, 0],
        [0, 0, L1],
        [r_elbow * c, r_elbow * s, z_elbow],
        [r_tip * c, r_tip * s, z_tip],
    ])


# ---------------------------------------------------------------------------
# 2) Trajectory generators — each returns an (N, 3) array of target points
# ---------------------------------------------------------------------------
CENTER = np.array([0.16, 0.0, 0.16])


def circle_path(n):
    t = np.linspace(0, 2 * np.pi, n)
    return CENTER + np.column_stack([0.05 * np.cos(t), 0.07 * np.sin(t), 0.04 * np.sin(t)])


def figure8_path(n):
    t = np.linspace(0, 2 * np.pi, n)
    return CENTER + np.column_stack([0.03 * np.sin(2 * t), 0.08 * np.sin(t), 0.05 * np.sin(2 * t)])


def square_path(n):
    corners = np.array([[-1, -1], [1, -1], [1, 1], [-1, 1], [-1, -1]]) * 0.06
    per_side = n // 4
    pts = []
    for a, b in zip(corners[:-1], corners[1:]):
        for k in np.linspace(0, 1, per_side, endpoint=False):
            y, z = a + k * (b - a)
            pts.append(CENTER + [0, y, z])
    return np.array(pts)


PATHS = {"circle": circle_path, "figure8": figure8_path, "square": square_path}


# ---------------------------------------------------------------------------
# 3) Main program
# ---------------------------------------------------------------------------
def main():
    parser = argparse.ArgumentParser(description="3-DOF arm IK animation")
    parser.add_argument("--path", choices=PATHS.keys(), default="figure8")
    parser.add_argument("--frames", type=int, default=160)
    parser.add_argument("--no-gif", action="store_true", help="do not save a GIF")
    args = parser.parse_args()

    targets = PATHS[args.path](args.frames)
    n = len(targets)

    # Solve IK for every frame up front (needed for the joint-angle plots)
    angles = np.array([inverse_kinematics(*p) for p in targets])
    angles_deg = np.degrees(angles)

    # --- Layout: 3D arm on the left, joint-angle plots on the right ---
    fig = plt.figure(figsize=(11, 5.5), facecolor=BG)
    gs = fig.add_gridspec(3, 2, width_ratios=[1.5, 1], hspace=0.35,
                          left=0.02, right=0.96, top=0.88, bottom=0.1)
    ax3d = fig.add_subplot(gs[:, 0], projection="3d")
    angle_axes = [fig.add_subplot(gs[i, 1]) for i in range(3)]

    fig.suptitle("3-DOF Robot Arm — Inverse Kinematics", color=TEXT,
                 fontsize=15, fontweight="bold")

    # --- 3D axes style ---
    ax3d.set_facecolor(BG)
    for axis in (ax3d.xaxis, ax3d.yaxis, ax3d.zaxis):
        axis.set_pane_color((0, 0, 0, 0))
        axis.label.set_color(MUTED)
        axis._axinfo["grid"]["color"] = (1, 1, 1, 0.08)
    ax3d.tick_params(colors=MUTED, labelsize=7)
    ax3d.set_xlim(-0.05, 0.25)
    ax3d.set_ylim(-0.15, 0.15)
    ax3d.set_zlim(0, 0.30)
    ax3d.set_box_aspect((0.30, 0.30, 0.30))
    ax3d.set_xlabel("x (m)")
    ax3d.set_ylabel("y (m)")
    ax3d.set_zlabel("z (m)")

    # Full target path (faint) and its shadow on the floor
    ax3d.plot(*targets.T, color=TRAIL, alpha=0.15, lw=1)
    ax3d.plot(targets[:, 0], targets[:, 1], 0 * targets[:, 2], color=MUTED, alpha=0.15, lw=1)

    # Arm links, each in its own color
    links = [ax3d.plot([], [], [], lw=w, color=c, solid_capstyle="round")[0]
             for w, c in zip([9, 7, 6], LINK_COLORS)]
    joints, = ax3d.plot([], [], [], "o", ms=7, color=TEXT)
    tip, = ax3d.plot([], [], [], "o", ms=8, color=TRAIL)
    shadow, = ax3d.plot([], [], [], lw=3, color="black", alpha=0.35)
    trail, = ax3d.plot([], [], [], lw=2, color=TRAIL)
    info = ax3d.text2D(0.02, 0.95, "", transform=ax3d.transAxes, color=TEXT,
                       family="monospace", fontsize=9, va="top")

    # --- Right side: joint angles over time ---
    labels = ["θ1 base", "θ2 shoulder", "θ3 elbow"]
    cursors = []
    for ax, data, color, label in zip(angle_axes, angles_deg.T, ANGLE_COLORS, labels):
        ax.set_facecolor(PANEL)
        ax.plot(data, color=color, lw=1, alpha=0.35)
        line, = ax.plot([], [], color=color, lw=2)
        dot, = ax.plot([], [], "o", color=color, ms=5)
        cursors.append((line, dot, data))
        ax.set_xlim(0, n - 1)
        pad = max(5, 0.15 * (data.max() - data.min()))
        ax.set_ylim(data.min() - pad, data.max() + pad)
        ax.set_ylabel(f"{label}\n(deg)", color=MUTED, fontsize=8)
        ax.tick_params(colors=MUTED, labelsize=7)
        for spine in ax.spines.values():
            spine.set_visible(False)
    angle_axes[-1].set_xlabel("frame", color=MUTED, fontsize=8)
    for ax in angle_axes[:-1]:
        ax.set_xticklabels([])

    # --- Called once per frame ---
    def update(i):
        pts = joint_positions(*angles[i])

        for k, link in enumerate(links):
            seg = pts[k:k + 2]
            link.set_data(seg[:, 0], seg[:, 1])
            link.set_3d_properties(seg[:, 2])

        joints.set_data(pts[1:3, 0], pts[1:3, 1])
        joints.set_3d_properties(pts[1:3, 2])
        tip.set_data([pts[3, 0]], [pts[3, 1]])
        tip.set_3d_properties([pts[3, 2]])
        shadow.set_data(pts[:, 0], pts[:, 1])
        shadow.set_3d_properties(np.zeros(4))

        start = max(0, i - 40)                       # trail of the last 40 frames
        trail.set_data(targets[start:i + 1, 0], targets[start:i + 1, 1])
        trail.set_3d_properties(targets[start:i + 1, 2])

        x, y, z = targets[i] * 100
        a1, a2, a3 = angles_deg[i]
        info.set_text(f"target  x={x:6.1f}  y={y:6.1f}  z={z:6.1f} cm\n"
                      f"joints  θ1={a1:6.1f}° θ2={a2:6.1f}° θ3={a3:6.1f}°")

        for line, dot, data in cursors:
            line.set_data(np.arange(i + 1), data[:i + 1])
            dot.set_data([i], [data[i]])

        ax3d.view_init(elev=22, azim=-60 + 40 * np.sin(2 * np.pi * i / n))  # gentle camera sway
        return links + [joints, tip, shadow, trail, info]

    anim = FuncAnimation(fig, update, frames=n, interval=40)

    if not args.no_gif:
        out = f"demo_{args.path}.gif"
        print(f"Saving {out} ...")
        anim.save(out, writer=PillowWriter(fps=25), dpi=90, savefig_kwargs={"facecolor": BG})
        print("Done!")

    plt.show()


if __name__ == "__main__":
    main()
