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
    try:
        os.killpg(process.pid, signal.SIGTERM)
        process.wait(timeout=4)
    except ProcessLookupError:
        process.wait()
    except subprocess.TimeoutExpired:
        os.killpg(process.pid, signal.SIGKILL)
        process.wait()


def launch(args):
    if sys.platform != "linux":
        raise RuntimeError("PX4 launcher needs Linux")
    sih = args.profile == "sih-flow"
    if not sih and not shutil.which("gz"):
        raise RuntimeError("missing Gazebo Harmonic (gz) on PATH")
    if not args.no_gui:
        try:
            import tkinter
            probe = tkinter.Tk()
            probe.destroy()
        except ImportError as error:
            raise RuntimeError("install python3-tk to start the navigation dashboard") from error
        except tkinter.TclError as error:
            raise RuntimeError(f"cannot open the navigation dashboard: {error}") from error
    px4 = args.px4_dir.resolve()
    build = px4 / "build" / ("px4_sitl_sih" if sih else "px4_sitl_default")
    binary = build / "bin" / "px4"
    model = "sihsim_quadx_flow" if sih else args.gz_target
    airframes = build / "etc" / "init.d-posix" / "airframes"
    if not os.access(binary, os.X_OK) or not any(airframes.glob(f"*_{model}")):
        raise RuntimeError(f"missing built PX4 SITL or airframe {model} in {build}")
    nav = args.nav.resolve()
    if not nav.is_file() or not os.access(nav, os.X_OK):
        raise RuntimeError(f"build the nav_sitl executable first: {nav}")

    env = os.environ.copy()
    for name in ("PX4_GZ_MODEL_NAME", "PX4_GZ_MODEL_POSE", "PX4_SYS_AUTOSTART"):
        env.pop(name, None)
    env.update(PX4_SIM_MODEL=model, PX4_SIM_SPEED_FACTOR="1",
               PX4_PARAM_COM_OBL_RC_ACT="4", PX4_PARAM_COM_RC_IN_MODE="4")
    world = None
    gazebo = None
    if sih or model == "gz_x500_flow":
        env.update(PX4_PARAM_EKF2_GPS_CTRL="0", PX4_PARAM_EKF2_EV_CTRL="0",
                   PX4_PARAM_EKF2_OF_CTRL="1")
    if args.profile == "arena" and model == "gz_x500_flow":
        env.update(PX4_PARAM_EKF2_HGT_REF="2", PX4_PARAM_EKF2_RNG_CTRL="2")
    if not sih:
        gz = px4 / "Tools" / "simulation" / "gz"
        plugins = build / "src" / "modules" / "simulation" / "gz_plugins"
        world = "indoor_lab" if args.profile == "arena" else "default"
        scene = (ROOT / "simulation" / "px4" if args.profile == "arena" else gz / "worlds") / f"{world}.sdf"
        if not scene.is_file() or not (gz / "models" / model.removeprefix("gz_") / "model.sdf").is_file():
            raise RuntimeError(f"missing Gazebo scene or PX4 model assets for {world}/{model}")
        if (model == "gz_x500_flow" or args.profile == "arena") and not (plugins / "libOpticalFlowSystem.so").is_file():
            raise RuntimeError(f"missing the PX4 Gazebo optical-flow plugin in {plugins}")
        env.update(GZ_PARTITION=f"rm_nav_sitl_{os.getpid()}", GZ_IP="127.0.0.1",
                   PX4_GZ_WORLD=world, PX4_GZ_STANDALONE="1", PX4_GZ_MODELS=str(gz / "models"),
                   GZ_SIM_SERVER_CONFIG_PATH=str(px4 / "src/modules/simulation/gz_bridge/server.config"))
        for name, paths in (
            ("GZ_SIM_RESOURCE_PATH", (scene.parent, gz / "models", gz / "worlds")),
            ("GZ_SIM_SYSTEM_PLUGIN_PATH", (plugins,)),
        ):
            existing = env.get(name)
            env[name] = os.pathsep.join([*map(str, paths), *([existing] if existing else [])])
        if args.profile == "arena":
            env["PX4_GZ_MODEL_POSE"] = "0,0,0.32,0,0,0"
        gazebo = ["gz", "sim", "-r", str(scene)] + (["-s"] if args.headless else [])

    directory = args.log_dir.resolve() if args.log_dir else ROOT / "build" / "sitl-logs" / datetime.now().strftime("%Y%m%d-%H%M%S-%f")
    directory.mkdir(parents=True, exist_ok=True)
    for name in ("nav.csv", "truth.csv", "px4.log", "gazebo.log", "truth.log", "gui.log", "px4"):
        if (directory / name).exists():
            raise RuntimeError(f"choose a fresh --log-dir to preserve {directory / name}")

    px4_work = directory / "px4"
    px4_work.mkdir()
    startup = px4_work / "rc.sitl"
    # X500 sets NAV_DLL_ACT after environment overrides. QGC is optional in this
    # loopback session, so apply that setting after the airframe startup.
    startup.write_text('. ./etc/init.d-posix/rcS\npx4-param --instance 0 set NAV_DLL_ACT 0\n',
                       encoding="utf-8")
    print(f"SITL logs: {directory}", flush=True)
    children = []

    def start(command, log=None):
        if log is None:
            process = subprocess.Popen(command, cwd=ROOT, env=env, start_new_session=True)
        else:
            with (directory / log).open("x", encoding="utf-8") as stream:
                process = subprocess.Popen(command, cwd=ROOT, env=env, stdin=subprocess.DEVNULL, stdout=stream,
                                           stderr=subprocess.STDOUT, start_new_session=True)
        children.append(process)
        return process

    try:
        gz_process = start(gazebo, log="gazebo.log") if gazebo else None
        px4_process = start([str(binary), "-d", "-s", startup.name, "-w", str(px4_work), str(build / "etc")],
                            log="px4.log")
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
            gui = start(command, log="gui.log")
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
                raise RuntimeError(f"dashboard closed before the scenario finished. Check {directory / 'gui.log'}")
            time.sleep(0.15)
        return navigator.returncode
    finally:
        for process in reversed(children):
            stop(process)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--px4-dir", required=True, type=Path)
    parser.add_argument("--nav", type=Path, default=ROOT / "build" / "nav-sitl" / "nav_sitl")
    parser.add_argument("--profile", choices=("x500", "arena", "sih-flow"), default="x500")
    parser.add_argument("--gz-target", choices=("gz_x500", "gz_x500_lidar_down", "gz_x500_flow"), default="gz_x500")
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
