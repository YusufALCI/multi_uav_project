#!/usr/bin/env python3

import argparse
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

import yaml


def load_config(config_path):
    with config_path.open("r", encoding="utf-8") as config_file:
        config = yaml.safe_load(config_file)

    if not isinstance(config, dict):
        raise ValueError("Simulation configuration must be a YAML mapping.")

    return config


def validate_config(config):
    uav_count = int(config["uav"]["count"])

    if not 1 <= uav_count <= 255:
        raise ValueError("uav.count must be between 1 and 255.")

    fdm = config["uav"]["fdm"]
    mavlink = config["uav"]["mavlink"]

    # sim_vehicle.py uses these default SITL/Gazebo port values.
    # Keep them aligned with simulation_generator.py and MAVROS.
    expected_values = {
        "fdm.gazebo_port_base": (fdm["gazebo_port_base"], 9002),
        "fdm.sitl_port_base": (fdm["sitl_port_base"], 9003),
        "fdm.port_step": (fdm["port_step"], 10),
        "mavlink.system_id_base": (mavlink["system_id_base"], 1),
        "mavlink.port_base": (mavlink["port_base"], 14550),
        "mavlink.port_step": (mavlink["port_step"], 10),
    }

    for name, (actual, expected) in expected_values.items():
        if int(actual) != expected:
            raise ValueError(
                f"{name} must currently be {expected}; received {actual}. "
                "Custom SITL port mapping is not implemented yet."
            )

    return uav_count


def resolve_frame_params(config_path, ardupilot_root):
    local_frame_params = config_path.parent / "frame.parm"

    if local_frame_params.is_file():
        return local_frame_params

    return ardupilot_root / "frame.parm"


def build_command(config, config_path, ardupilot_root, uav_count):
    sim_vehicle = ardupilot_root / "Tools" / "autotest" / "sim_vehicle.py"
    frame_params = resolve_frame_params(config_path, ardupilot_root)

    if not sim_vehicle.is_file():
        raise FileNotFoundError(f"sim_vehicle.py not found: {sim_vehicle}")

    if not frame_params.is_file():
        raise FileNotFoundError(f"Frame parameter file not found: {frame_params}")

    vehicle_dir = ardupilot_root / "ArduCopter"

    if not vehicle_dir.is_dir():
        raise FileNotFoundError(f"ArduCopter directory not found: {vehicle_dir}")

    sim_address = str(config["uav"]["fdm"].get("address", "127.0.0.1"))

    command = [
        sys.executable,
        str(sim_vehicle),
        "-v", "ArduCopter",
        "-f", "JSON",
        "-I", "0",
        "-n", str(uav_count),
        "--auto-sysid",
        "--no-mavproxy",
        "-w",
        f"--add-param-file={frame_params}",
        f"--sim-address={sim_address}",
    ]

    return command, vehicle_dir


def run_sitl(command, vehicle_dir):
    print("\n===== STARTING ARDUPILOT SITL =====", flush=True)
    print(f"Working directory: {vehicle_dir}", flush=True)
    print(f"Command: {' '.join(command)}", flush=True)

    # Prevent sim_vehicle.py from opening separate GUI terminals.
    # SITL children and MAVProxy will inherit the manager's process group.
    child_env = os.environ.copy()
    child_env["DISPLAY"] = ""
    child_env.pop("SITL_RITW_TERMINAL", None)
    child_env.pop("TMUX", None)
    child_env.pop("STY", None)
    child_env.pop("ZELLIJ", None)

    process = subprocess.Popen(
        command,
        cwd=str(vehicle_dir),
        env=child_env,
        start_new_session=True,
    )

    def stop_process(signum, _frame):
        pgid = process.pid

        def group_exists():
            try:
                os.killpg(pgid, 0)
                return True
            except ProcessLookupError:
                return False
            except PermissionError:
                return True

        def wait_for_group(timeout):
            deadline = time.monotonic() + timeout
            while group_exists() and time.monotonic() < deadline:
                time.sleep(0.2)
            return not group_exists()

        print(
            f"Received signal {signum}; stopping process group {pgid}...",
            flush=True,
        )

        try:
            os.killpg(pgid, signal.SIGINT)
        except ProcessLookupError:
            pass

        if not wait_for_group(20):
            print("Process group still active; sending SIGTERM.", flush=True)
            try:
                os.killpg(pgid, signal.SIGTERM)
            except ProcessLookupError:
                pass

        if not wait_for_group(5):
            print("Process group still active; sending SIGKILL.", flush=True)
            try:
                os.killpg(pgid, signal.SIGKILL)
            except ProcessLookupError:
                pass

        process.wait()
        raise SystemExit(128 + signum)

    previous_sigint = signal.signal(signal.SIGINT, stop_process)
    previous_sigterm = signal.signal(signal.SIGTERM, stop_process)

    try:
        return process.wait()
    finally:
        signal.signal(signal.SIGINT, previous_sigint)
        signal.signal(signal.SIGTERM, previous_sigterm)


def main():
    parser = argparse.ArgumentParser(
        description="Manage a dynamically sized ArduPilot SITL simulation."
    )

    default_config = (
        Path(__file__).resolve().parents[1]
        / "config"
        / "simulation.yaml"
    )

    parser.add_argument(
        "--config",
        type=Path,
        default=default_config,
        help="Path to the simulation YAML configuration.",
    )
    parser.add_argument(
        "--ardupilot-root",
        type=Path,
        default=Path.home() / "ardupilot",
        help="ArduPilot source directory.",
    )
    parser.add_argument(
        "--uav-count",
        type=int,
        default=None,
        help="Override the UAV count from the YAML configuration.",
    )

    args = parser.parse_args()

    try:
        resolved_config_path = args.config.expanduser().resolve()
        config = load_config(resolved_config_path)

        if args.uav_count is not None:
            config["uav"]["count"] = args.uav_count

        uav_count = validate_config(config)

        command, vehicle_dir = build_command(
            config,
            resolved_config_path,
            args.ardupilot_root.expanduser().resolve(),
            uav_count,
        )

        print(f"Configured UAV count: {uav_count}", flush=True)
        print("Expected isolated SITL TCP MAVLink mapping:", flush=True)

        for index in range(uav_count):
            print(
                f"  UAV{index + 1}: "
                f"instance={index}, "
                f"SYSID={index + 1}, "
                f"TCP=127.0.0.1:{5760 + index * 10}",
                flush=True,
            )

        return run_sitl(command, vehicle_dir)

    except (KeyError, TypeError, ValueError, OSError, yaml.YAMLError) as error:
        print(f"SITL manager error: {error}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
