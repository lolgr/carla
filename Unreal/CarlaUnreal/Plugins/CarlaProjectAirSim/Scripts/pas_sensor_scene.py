"""Shared scene and client setup for the CARLA/Project AirSim sensor demos."""

import argparse
import json
import math
import os
import sys
from pathlib import Path

from follow_carla_autopilot import (
    DEFAULT_CARLA_PYD,
    DEFAULT_PROJECT_AIRSIM_ROOT,
    PLUGIN_DIR,
    load_carla_module,
)


SCENE_TEMPLATE = PLUGIN_DIR / "Config" / "CarlaProjectAirSimDroneScene.json"
LIDAR_ID = "SurveyLiDAR"


def add_connection_options(parser):
    parser.add_argument("--host", default="127.0.0.1", help="CARLA RPC host")
    parser.add_argument("--port", type=int, default=2000, help="CARLA RPC port")
    parser.add_argument("--pas-host", default="127.0.0.1", help="Project AirSim host")
    parser.add_argument("--topics-port", type=int, default=8989)
    parser.add_argument("--services-port", type=int, default=8990)
    parser.add_argument("--startup-wait", type=float, default=0,
                        help="Seconds to allow for Unreal asset warm-up before loading a scene")


def connect_carla(args):
    if "CARLA_PYD" in os.environ or DEFAULT_CARLA_PYD.is_file():
        carla = load_carla_module()
    else:
        import carla

    client = carla.Client(args.host, args.port)
    client.set_timeout(20.0)
    return carla, client.get_world()


def make_pas_client(args):
    root = Path(os.environ.get("PROJECT_AIRSIM_ROOT", DEFAULT_PROJECT_AIRSIM_ROOT))
    source = root / "client" / "python" / "projectairsim" / "src"
    if source.is_dir():
        sys.path.insert(0, str(source))

    from projectairsim import ProjectAirSimClient

    return ProjectAirSimClient(address=args.pas_host, port_topics=args.topics_port,
                               port_services=args.services_port)


def xyz_string(position):
    return " ".join(f"{value:.6f}" for value in position)


def make_scene(scene_id, positions, sensors, *, fixed=False):
    scene = json.loads(SCENE_TEMPLATE.read_text(encoding="utf-8"))
    robot = scene["actors"][0]["robot-config"]
    robot["sensors"] = sensors
    if fixed:
        robot["physics-type"] = "non-physics"
    scene["id"] = scene_id
    scene["actors"] = [
        {"type": "robot", "name": name, "origin": {"xyz": xyz_string(position),
                                                   "rpy-deg": "0 0 0"},
         "robot-config": robot}
        for name, position in positions.items()
    ]
    scene["clock"]["pause-on-start"] = not fixed
    return scene


def load_scene(client, scene):
    from projectairsim import World

    # Match the adapter's follow demo. World.__init__ imports a trajectory into
    # its default scene; that scene may be absent in the combined simulator.
    world = World.__new__(World)
    world.client = client
    world.sim_instance_idx = -1
    world.load_scene(scene)
    return world


def lidar_config(range_m, points_per_second):
    return {
        "id": LIDAR_ID,
        "type": "lidar",
        "lidar-type": "generic_cylindrical",
        "enabled": True,
        "parent-link": "Frame",
        "origin": {"xyz": "0 0 0.2", "rpy-deg": "0 0 0"},
        "number-of-channels": 16,
        "range": range_m,
        "points-per-second": points_per_second,
        "horizontal-rotation-frequency": 5,
        "horizontal-fov-start-deg": 0,
        "horizontal-fov-end-deg": 360,
        "vertical-fov-upper-deg": -10,
        "vertical-fov-lower-deg": -85,
        "disable-self-hits": True,
        "draw-debug-points": False,
        "report-frequency": 5,
        "report-point-cloud": True,
        "report-no-return-points": False,
    }


def positive_float(value):
    number = float(value)
    if not math.isfinite(number) or number <= 0:
        raise argparse.ArgumentTypeError("expected a finite number greater than zero")
    return number
