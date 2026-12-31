"""Run a free-base trial, optionally with an interactive viewer or video."""

import argparse
import json
import subprocess
import time
from contextlib import ExitStack, contextmanager
from pathlib import Path

import mujoco as mj
import numpy as np

from model import ROOT, model, xml

ACTIONS = ("stand", "walk", "front", "back")


def targets(action, dt):
    if action == "stand":
        return np.zeros((round(3 / dt), 18))
    path = ROOT / "motions" / (action + ".csv")
    header = path.read_text().splitlines()[0]
    if header != "# seconds," + ",".join(f"id{i}" for i in range(1, 19)):
        raise ValueError("Motion columns must follow servo ID order")
    values = np.loadtxt(path, delimiter=",")
    if (
        values.shape[1] != 19
        or not np.isfinite(values).all()
        or not np.all(np.diff(values[:, 0]) > 0)
    ):
        raise ValueError("Invalid trajectory")
    times = np.arange(round(values[-1, 0] / dt) + 1) * dt
    return np.column_stack(
        [np.interp(times, values[:, 0], a) for a in np.radians(values[:, 1:].T)]
    )


def initial(m, action):
    d = mj.MjData(m)
    if action in ("front", "back"):
        d.qpos[3:7] = np.array([1, 0, 1 if action == "front" else -1, 0]) / np.sqrt(2)
        d.qpos[2] = 0.044 if action == "front" else 0.057
    mj.mj_forward(m, d)
    return d


def on_feet(m, d):
    ground = m.geom("floor").id
    contacts = {
        int(j if i == ground else i) for i, j in d.contact.geom if ground in (i, j)
    }
    return contacts == {m.geom("left_sole").id, m.geom("right_sole").id}


def simulate(m, action, frame=None):
    dt = m.opt.timestep
    commands = targets(action, dt)
    if np.any(commands < m.actuator_ctrlrange[:, 0]) or np.any(
        commands > m.actuator_ctrlrange[:, 1]
    ):
        raise ValueError("Target outside configured angle limits")
    d = initial(m, action)
    warm = round(0.6 / dt)
    total = warm + len(commands)
    stable = True
    low = np.inf
    start = None
    for step in range(total):
        if step == warm:
            start = d.qpos[:2].copy()
        if step >= warm:
            d.ctrl[:] = commands[step - warm]
        mj.mj_step(m, d)
        if (
            not np.isfinite(d.qpos).all()
            or not np.isfinite(d.qvel).all()
            or d.warning.number.any()
        ):
            raise RuntimeError(f"Unstable simulation at step {step}")
        low = min(low, d.qpos[2])
        if step >= total - round(0.5 / dt):
            stable &= (
                d.qpos[2] > 0.13
                and d.qpos[4] ** 2 + d.qpos[5] ** 2 < np.sin(np.pi / 24) ** 2
                and on_feet(m, d)
            )
        if frame and step % 20 == 0:
            frame(d)
    dx, dy = (d.qpos[:2] - start) * 1000
    return {
        "motion": action,
        "success": bool(stable and (action != "walk" or (dx > 100 and low > 0.105))),
        "forward_mm": round(float(dx), 1),
        "left_mm": round(float(dy), 1),
        "height_mm": round(float(d.qpos[2]) * 1000, 1),
        "min_height_mm": round(float(low) * 1000, 1),
        "mass_g": round(float(m.body_mass.sum() * 1000), 2),
        "tilt_deg": round(
            float(
                np.degrees(
                    np.arccos(np.clip(1 - 2 * (d.qpos[4] ** 2 + d.qpos[5] ** 2), -1, 1))
                )
            ),
            2,
        ),
    }


@contextmanager
def video(m, dest):
    dest.parent.mkdir(parents=True, exist_ok=True)
    args = [
        "ffmpeg",
        "-hide_banner",
        "-loglevel",
        "error",
        "-y",
        "-f",
        "rawvideo",
        "-pix_fmt",
        "rgb24",
        "-s",
        "640x480",
        "-r",
        "25",
        "-i",
        "-",
    ]
    if dest.suffix == ".gif":
        args.extend(
            [
                "-vf",
                "fps=12,scale=480:-1:flags=lanczos,split[a][b];[a]palettegen[p];[b][p]paletteuse",
            ]
        )
    elif dest.suffix == ".mp4":
        args.extend(
            ["-c:v", "libx264", "-pix_fmt", "yuv420p", "-movflags", "+faststart"]
        )
    else:
        raise ValueError("Use .mp4 or .gif")
    camera = mj.MjvCamera()
    mj.mjv_defaultCamera(camera)
    camera.azimuth = 132
    camera.elevation = -15
    camera.distance = 0.52
    with (
        mj.Renderer(m, height=480, width=640) as renderer,
        subprocess.Popen([*args, str(dest)], stdin=subprocess.PIPE) as proc,
    ):

        def capture(d):
            camera.lookat[:] = [*d.qpos[:2], 0.11]
            renderer.update_scene(d, camera=camera)
            proc.stdin.write(renderer.render().tobytes())

        yield capture
        proc.stdin.close()
        if proc.wait():
            raise RuntimeError("ffmpeg failed")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", choices=ACTIONS, default="stand", nargs="?")
    parser.add_argument("--viewer", action="store_true")
    parser.add_argument("--record", type=Path)
    parser.add_argument(
        "--export", type=Path, help="Write MJCF with absolute paths to this checkout"
    )
    parser.add_argument("--friction", type=float, default=0.8)
    parser.add_argument("--torque", type=float, default=0.32)
    parser.add_argument("--battery-g", type=float, default=29)
    parser.add_argument("--require-success", action="store_true")
    args = parser.parse_args()
    settings = {
        "torque": args.torque,
        "friction": args.friction,
        "battery_g": args.battery_g,
    }
    if args.export:
        args.export.parent.mkdir(parents=True, exist_ok=True)
        args.export.write_text(xml(**settings))
    m = model(visual=bool(args.viewer or args.record), **settings)
    with ExitStack() as stack:
        capture = stack.enter_context(video(m, args.record)) if args.record else None
        if args.viewer:
            from mujoco import viewer

            display = mj.MjData(m)
            window = stack.enter_context(viewer.launch_passive(m, display))
            window.cam.distance = 0.6
            window.cam.lookat[2] = 0.1
            window.cam.azimuth = 132
            window.cam.elevation = -15
        start = time.monotonic()

        def frame(d):
            if capture:
                capture(d)
            if args.viewer:
                if not window.is_running():
                    raise SystemExit()
                display.qpos[:] = d.qpos
                display.qvel[:] = d.qvel
                display.ctrl[:] = d.ctrl
                display.time = d.time
                mj.mj_forward(m, display)
                window.cam.lookat[:2] = d.qpos[:2]
                window.sync()
                time.sleep(max(0, start + d.time - time.monotonic()))

        result = simulate(m, args.action, frame if capture or args.viewer else None)
        print(json.dumps(result), flush=True)
        if args.viewer:
            while window.is_running():
                window.sync()
                time.sleep(0.04)
    if args.require_success and not result["success"]:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
