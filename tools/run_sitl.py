"""Start a local PX4 test, optional Gazebo world, and the navigation dashboard."""

import argparse
from datetime import datetime
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import time


ROOT = Path(__file__).resolve().parents[1]


def stop(process):
    # Each Linux simulator is started in its own process group.
    if process.poll() is None:
        try:
            os.killpg(process.pid, signal.SIGTERM)
        except ProcessLookupError:
            process.wait()
            return
        try:
            process.wait(timeout=4)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.wait()


def launch(args):
    if sys.platform != "linux":
        raise RuntimeError("PX4 launcher needs Ubuntu or WSL2 with an installed Ubuntu distribution")
    import pty

    dependencies = ["make"] + ([] if args.profile == "sih-flow" else ["gz"])
    for dependency in dependencies:
        if shutil.which(dependency) is None:
            raise RuntimeError(f"missing {dependency} on PATH")
    if not args.no_gui:
        import tkinter
        probe = tkinter.Tk()
        probe.withdraw()
        probe.destroy()
    px4 = args.px4_dir.resolve()
    if not (px4 / "ROMFS" / "px4fmu_common" / "init.d-posix").is_dir():
        raise RuntimeError("--px4-dir must be an existing PX4-Autopilot source checkout")
    nav = args.nav.resolve()
    if not nav.is_file() or not os.access(nav, os.X_OK):
        raise RuntimeError(f"build the nav_sitl executable first: {nav}")

    env = os.environ.copy()
    env["GZ_PARTITION"] = f"rm_nav_sitl_{os.getpid()}"
    env["PX4_SIM_SPEED_FACTOR"] = "1"
    env["PX4_PARAM_COM_OBL_RC_ACT"] = "4"  # Land in the supported simulation profile.
    env["PX4_PARAM_COM_RC_IN_MODE"] = "4"
    for name in ("HEADLESS", "PX4_GZ_STANDALONE", "PX4_GZ_MODEL_NAME", "PX4_GZ_MODEL_POSE"):
        env.pop(name, None)
    if args.headless:
        env["HEADLESS"] = "1"
    world = None
    gazebo = None
    if args.profile == "sih-flow":
        frames = px4 / "ROMFS" / "px4fmu_common" / "init.d-posix" / "airframes"
        if not list(frames.glob("*_sihsim_quadx_flow")):
            raise RuntimeError("this PX4 checkout does not provide the sihsim_quadx_flow airframe")
        env.update(PX4_PARAM_EKF2_GPS_CTRL="0", PX4_PARAM_EKF2_EV_CTRL="0", PX4_PARAM_EKF2_OF_CTRL="1")
        px4_command = ["make", "px4_sitl_sih", "sihsim_quadx_flow"]
    else:
        px4_command = ["make", "px4_sitl", args.gz_target]
        world = "default"
        env["PX4_GZ_WORLD"] = world
        if args.profile == "arena":
            world = "indoor_lab"
            scene = ROOT / "simulation" / "px4" / f"{world}.sdf"
            resources = str(scene.parent)
            existing = env.get("GZ_SIM_RESOURCE_PATH")
            env["GZ_SIM_RESOURCE_PATH"] = resources + (os.pathsep + existing if existing else "")
            env.update(PX4_GZ_WORLD=world, PX4_GZ_STANDALONE="1",
                       PX4_GZ_MODEL_POSE="0,0,0.32,0,0,0")
            gazebo = ["gz", "sim", "-r", str(scene)] + (["-s"] if args.headless else [])

    directory = args.log_dir.resolve() if args.log_dir else ROOT / "build" / "sitl-logs" / datetime.now().strftime("%Y%m%d-%H%M%S-%f")
    directory.mkdir(parents=True, exist_ok=True)
    for name in ("nav.csv", "truth.csv", "px4.log", "gazebo.log", "truth.log"):
        if (directory / name).exists():
            raise RuntimeError(f"choose a fresh --log-dir to preserve {directory / name}")

    print(f"SITL logs: {directory}", flush=True)
    children = []

    def start(command, cwd=ROOT, log=None, stdin=None):
        if log is None:
            process = subprocess.Popen(command, cwd=cwd, env=env, start_new_session=True)
        else:
            with (directory / log).open("x", encoding="utf-8") as stream:
                process = subprocess.Popen(command, cwd=cwd, env=env, stdin=stdin, stdout=stream,
                                           stderr=subprocess.STDOUT, start_new_session=True)
        children.append(process)
        return process

    main_pty, child_pty = pty.openpty()
    try:
        gz_process = start(gazebo, log="gazebo.log") if gazebo else None
        px4_process = start(px4_command, cwd=px4, log="px4.log", stdin=child_pty)
        if world:
            model = args.model or args.gz_target.removeprefix("gz_") + "_0"
            start([sys.executable, str(ROOT / "tools" / "gazebo_truth.py"),
                   "--world", world, "--model", model, "--output", str(directory / "truth.csv")],
                  log="truth.log")
        gui = None
        if not args.no_gui:
            command = [sys.executable, str(ROOT / "tools" / "nav_debug.py"), "--log", str(directory / "nav.csv")]
            if world:
                command.extend(("--truth", str(directory / "truth.csv")))
            if args.scenario == "velocity":
                command.append("--velocity")
            gui = start(command)
        command = [str(nav), "--fly", "--scenario", args.scenario,
                   "--duration-s", str(args.duration_s), "--log", str(directory / "nav.csv")]
        for waypoint in args.waypoint:
            command.extend(["--waypoint", *map(str, waypoint)])
        navigator = start(command)
        while navigator.poll() is None:
            if px4_process.poll() is not None:
                raise RuntimeError(f"PX4 exited during the session. Check {directory / 'px4.log'}")
            if gz_process and gz_process.poll() is not None:
                raise RuntimeError(f"Gazebo exited during the session. Check {directory / 'gazebo.log'}")
            if gui and gui.poll() is not None:
                raise RuntimeError("dashboard closed before the scenario finished")
            time.sleep(0.15)
        return navigator.returncode
    finally:
        try:
            for process in reversed(children):
                stop(process)
        finally:
            os.close(child_pty)
            os.close(main_pty)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--px4-dir", required=True, type=Path)
    parser.add_argument("--nav", type=Path, default=ROOT / "build" / "nav-sitl" / "nav_sitl")
    parser.add_argument("--profile", choices=("x500", "arena", "sih-flow"), default="x500")
    parser.add_argument("--gz-target", choices=("gz_x500", "gz_x500_lidar_down"), default="gz_x500")
    parser.add_argument("--model", help="Gazebo model entity name for pose recording")
    parser.add_argument("--scenario", choices=("waypoint", "velocity"), default="waypoint")
    parser.add_argument("--waypoint", action="append", nargs=3, type=float, default=[],
                        metavar=("EAST", "NORTH", "UP"))
    parser.add_argument("--log-dir", type=Path)
    parser.add_argument("--duration-s", type=int, default=120)
    parser.add_argument("--headless", action="store_true")
    parser.add_argument("--no-gui", action="store_true")
    args = parser.parse_args()
    try:
        return launch(args)
    except (RuntimeError, OSError) as error:
        print(error, file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        return 130


if __name__ == "__main__":
    raise SystemExit(main())
