"""Render media/patrol.gif without ROS, using the exact same core classes the
ROS 2 nodes use (World, DiffDrive, Lidar, PatrolController).

Run from the repo root:  python scripts/render_demo.py
"""
import io
import os
import sys

import imageio.v2 as imageio
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.patches import Circle, Rectangle  # noqa: E402

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from patrol_robot.core import DiffDrive, Lidar, PatrolController, World  # noqa: E402

COLORS = {"DRIVING": "tab:blue", "AVOIDING": "tab:orange", "PAUSED": "tab:gray", "IDLE": "k"}


def main(path="media/patrol.gif", seconds=75, dt=0.1):
    world = World()
    robot = DiffDrive(world, 1.2, 1.2, 0.0)
    lidar = Lidar(world)
    ctrl = PatrolController()
    trail, frames = [], []
    for k in range(int(seconds / dt)):
        ranges = lidar.scan(*robot.pose)
        v, w = ctrl.update(robot.pose, ranges, lidar.angles)
        robot.step(v, w, dt)
        trail.append((robot.x, robot.y, ctrl.state))
        if k % 6:
            continue
        fig, ax = plt.subplots(figsize=(6.4, 5.4))
        ax.add_patch(Rectangle((0, 0), world.width, world.height, fill=False, lw=3))
        for cx, cy, r in world.circles:
            ax.add_patch(Circle((cx, cy), r, color="dimgray"))
        for x0, y0, x1, y1 in world.boxes:
            ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, color="dimgray"))
        # Lidar hits
        hx = robot.x + ranges * np.cos(lidar.angles + robot.theta)
        hy = robot.y + ranges * np.sin(lidar.angles + robot.theta)
        ax.scatter(hx, hy, s=3, c="red", alpha=0.6, label="/scan hits")
        wps = np.array(ctrl.p.waypoints)
        ax.plot(*np.vstack([wps, wps[:1]]).T, "g:", lw=1)
        ax.scatter(wps[:, 0], wps[:, 1], marker="s", c="g", s=60, label="waypoints")
        ax.scatter(*ctrl.goal, marker="*", c="gold", s=250, edgecolors="k", zorder=5, label="current goal")
        t = np.array([(x, y) for x, y, _ in trail])
        cs = [COLORS[s] for _, _, s in trail]
        ax.scatter(t[:, 0], t[:, 1], c=cs, s=2)
        ax.add_patch(Circle((robot.x, robot.y), robot.radius, color=COLORS[ctrl.state], zorder=6))
        ax.plot([robot.x, robot.x + 0.35 * np.cos(robot.theta)],
                [robot.y, robot.y + 0.35 * np.sin(robot.theta)], "k-", lw=2, zorder=7)
        ax.set_xlim(-0.3, world.width + 0.3); ax.set_ylim(-0.3, world.height + 0.3)
        ax.set_aspect("equal"); ax.set_xticks([]); ax.set_yticks([])
        ax.set_title(f"t = {k * dt:4.1f} s   state: {ctrl.state}   lap {ctrl.laps}")
        ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.01), ncol=3, fontsize=8, frameon=False)
        fig.tight_layout()
        buf = io.BytesIO(); fig.savefig(buf, format="png", dpi=65); plt.close(fig)
        buf.seek(0); frames.append(imageio.imread(buf))
    imageio.mimsave(path, frames, duration=0.08, loop=0)
    print("wrote", path, len(frames), "frames")


if __name__ == "__main__":
    main()
