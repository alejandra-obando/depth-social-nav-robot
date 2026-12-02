"""Animated GIF of the neural architecture driving the robot in the simulated room.

    python -m simulation.animate_neural --scenario full --seed 0 --out docs/media/neural_network_sim.gif

Left: the room seen from above (robot, guide person, people walking, obstacles).
Right, from top to bottom, the state of the network at that instant:
  1. the person-direction neural field (Amari field over the robot's surroundings),
  2. the winner-take-all behaviour units and the bistable phase neuron,
  3. the front and rear link neurons (leaky integrators fed by the D415 and the C270).

The run is the same one as `simulation.run_exam`; this script only records the network state at each
step and draws it. Needs ffmpeg on the PATH.
"""

import argparse
import shutil
import subprocess
import tempfile
from pathlib import Path

import numpy as np

from neural.models.behaviour_selector import BEHAVIOURS
from neural.models.social_nav_net import SocialNavNet

from . import run_exam
from . import world as W

PHASE_COLOR = {1: "#e07b00", 2: "#1a9a50"}


class RecordingNet(SocialNavNet):
    """SocialNavNet that keeps a snapshot of its internal state after every step."""

    snapshots = []

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        RecordingNet.snapshots = []

    def step(self, frame, dt):
        cmd = super().step(frame, dt)
        RecordingNet.snapshots.append(dict(
            field_u=self.person_field.u.copy(),
            theta_person=cmd.debug["theta_person"],
            units=self.selector.net.u.copy(),
            phase_p=self.selector.phase_neuron.p,
            front_link=self.front_link.u,
            rear_link=self.rear_link.u,
            obstacles=self._sectors(frame.scan_angles, frame.scan_ranges),
            yaw=frame.odom[2],
            behaviour=cmd.behaviour,
            phase=cmd.phase,
            v=cmd.v,
            omega=cmd.omega,
        ))
        return cmd


def draw_frames(log, snaps, layout, field_x, sector_angles, out_dir, every, dpi):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Circle, Polygon, Rectangle

    rx, ry = np.array(log["rx"]), np.array(log["ry"])
    px, py = np.array(log["px"]), np.array(log["py"])
    phase = np.array(log["phase"])
    deg = np.degrees(field_x)

    fig = plt.figure(figsize=(10, 5.4), facecolor="white")
    grid = fig.add_gridspec(3, 2, width_ratios=[1.05, 1], hspace=0.75, wspace=0.18,
                            left=0.04, right=0.98, top=0.9, bottom=0.08)
    ax_room = fig.add_subplot(grid[:, 0])
    ax_field = fig.add_subplot(grid[0, 1])
    ax_sel = fig.add_subplot(grid[1, 1])
    ax_link = fig.add_subplot(grid[2, 1])

    frames = range(0, len(snaps), every)
    for n, k in enumerate(frames):
        s = snaps[k]
        for ax in (ax_room, ax_field, ax_sel, ax_link):
            ax.cla()

        # Room.
        ax_room.add_patch(Rectangle((0, 0), W.ROOM, W.ROOM, fill=False, lw=2))
        ax_room.plot([W.START[0], W.GOAL[0]], [W.START[1], W.GOAL[1]], color="0.85", lw=1, ls=":")
        for x, y in layout.stacks:
            ax_room.add_patch(Rectangle((x - 0.125, y - 0.125), 0.25, 0.25, color="#a0663a"))
        for x, y, _ in layout.briefcases:
            ax_room.add_patch(Rectangle((x - 0.225, y - 0.075), 0.45, 0.15, color="#333344"))
        for wx, wy in log["walkers"][k]:
            ax_room.add_patch(Circle((wx, wy), 0.2, color="0.6"))
        for ph in (1, 2):
            m = phase[:k + 1] == ph
            ax_room.plot(rx[:k + 1][m], ry[:k + 1][m], ".", ms=1.5, color=PHASE_COLOR[ph])
        ax_room.add_patch(Circle((px[k], py[k]), 0.2, color="#3a78c8"))
        yaw = W.START_YAW + s["yaw"]
        tri = np.array([[0.3, 0], [-0.18, 0.16], [-0.18, -0.16]])
        rot = np.array([[np.cos(yaw), -np.sin(yaw)], [np.sin(yaw), np.cos(yaw)]])
        ax_room.add_patch(Polygon(tri @ rot.T + [rx[k], ry[k]], color=PHASE_COLOR[s["phase"]]))
        ax_room.set_aspect("equal"); ax_room.set_xlim(-0.2, 7.2); ax_room.set_ylim(-0.2, 7.2)
        ax_room.set_xticks([]); ax_room.set_yticks([])
        ax_room.set_title(f"t = {log['t'][k]:5.1f} s   phase {s['phase']}   behaviour: {s['behaviour']}",
                          fontsize=10, color=PHASE_COLOR[s["phase"]], loc="left")

        # Neural field.
        u = s["field_u"]
        ax_field.fill_between(deg, -6, u, where=u > 0, color="#6a3d9a", alpha=0.35)
        ax_field.plot(deg, u, color="#6a3d9a", lw=1.5)
        ax_field.axhline(0, color="0.5", lw=0.6)
        obs = np.clip(s["obstacles"], 0, 3)
        ax_field.bar(np.degrees(sector_angles), -(3 - obs) / 3 * 2, bottom=-4.2,
                     width=360 / len(sector_angles) * 0.9, color="#a0663a", alpha=0.5)
        if s["theta_person"] is not None:
            ax_field.axvline(np.degrees(s["theta_person"]), color="#3a78c8", lw=1, ls="--")
        ax_field.set_xlim(-180, 180); ax_field.set_ylim(-6.5, 4)
        ax_field.set_xticks([-180, -90, 0, 90, 180])
        ax_field.tick_params(labelsize=7)
        ax_field.set_title("Person-direction neural field u(θ)  (brown: LiDAR obstacles, near = tall)",
                           fontsize=8, loc="left")
        ax_field.set_xlabel("direction around the robot [deg], 0 = straight ahead", fontsize=7)

        # Behaviour selector.
        units = np.maximum(s["units"], 0)
        colors = ["#6a3d9a" if b == s["behaviour"] else "0.75" for b in BEHAVIOURS]
        ax_sel.bar(range(len(BEHAVIOURS)), units, color=colors)
        ax_sel.bar(len(BEHAVIOURS) + 0.6, s["phase_p"], color=PHASE_COLOR[s["phase"]], width=0.8)
        ax_sel.set_xticks(list(range(len(BEHAVIOURS))) + [len(BEHAVIOURS) + 0.6])
        ax_sel.set_xticklabels(list(BEHAVIOURS) + ["phase\nneuron"], fontsize=7)
        ax_sel.set_ylim(0, 1.4); ax_sel.tick_params(labelsize=7)
        ax_sel.set_title("Winner-take-all behaviour units (basal-ganglia style selection)",
                         fontsize=8, loc="left")

        # Links and motor output.
        ax_link.barh([1, 0], [s["front_link"], s["rear_link"]], color=["#e07b00", "#1a9a50"])
        ax_link.axvline(0.6, color="0.4", lw=0.8, ls="--")
        ax_link.set_yticks([1, 0]); ax_link.set_yticklabels(["front link\n(D415)", "rear link\n(C270)"],
                                                            fontsize=7)
        ax_link.set_xlim(0, 1.05); ax_link.tick_params(labelsize=7)
        ax_link.set_title(f"Link neurons (dashed: on threshold)    v = {s['v']:.2f} m/s   "
                          f"ω = {s['omega']:+.2f} rad/s", fontsize=8, loc="left")

        fig.suptitle("Neural architecture driving the robot (simulation, both exam phases)", fontsize=11)
        for t in list(fig.texts):
            if t is not fig._suptitle:
                t.remove()
        fig.text(0.04, 0.025, "blue = guided person   grey = people walking   brown = obstacles   "
                 "orange / green track = phase 1 / phase 2", fontsize=7, color="0.4")
        fig.savefig(out_dir / f"f{n:05d}.png", dpi=dpi)
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--scenario", default="full", choices=["empty", "static", "moving", "people", "full"])
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--every", type=int, default=8, help="draw one frame every N control steps (0.05 s each)")
    ap.add_argument("--fps", type=int, default=12)
    ap.add_argument("--width", type=int, default=860, help="GIF width in pixels")
    ap.add_argument("--out", default="docs/media/neural_network_sim.gif")
    args = ap.parse_args()
    if shutil.which("ffmpeg") is None:
        raise SystemExit("ffmpeg is needed to write the GIF")

    run_exam.SocialNavNet = RecordingNet
    summary, log = run_exam.run(args.scenario, args.seed, plot=False, quiet=True,
                                tag=f"animation_{args.scenario}_seed{args.seed}")
    snaps = RecordingNet.snapshots
    print(f"phase 1: {summary['phase1_completed']}  phase 2: {summary['phase2_completed']}  "
          f"steps: {len(snaps)}")

    net = SocialNavNet()
    layout = W.make_layout(args.scenario, args.seed)
    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory() as tmp:
        tmp = Path(tmp)
        draw_frames(log, snaps, layout, net.person_field.x, net.sector_angles, tmp, args.every, dpi=100)
        palette = tmp / "palette.png"
        scale = f"fps={args.fps},scale={args.width}:-1:flags=lanczos"
        subprocess.run(["ffmpeg", "-v", "error", "-y", "-framerate", str(args.fps), "-i", str(tmp / "f%05d.png"),
                        "-vf", f"{scale},palettegen=max_colors=96", str(palette)], check=True)
        subprocess.run(["ffmpeg", "-v", "error", "-y", "-framerate", str(args.fps), "-i", str(tmp / "f%05d.png"),
                        "-i", str(palette), "-lavfi", f"{scale}[x];[x][1:v]paletteuse=dither=bayer:bayer_scale=4",
                        str(out)], check=True)
    print(f"written {out} ({out.stat().st_size / 1e6:.1f} MB)")


if __name__ == "__main__":
    main()
