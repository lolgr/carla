"""Spawn a grounded CARLA autopilot car and make AirSim Drone1 follow it.

The script runs until Ctrl+C by default. CARLA owns the spawned vehicle and
Traffic Manager; Project AirSim owns Drone1 and its flight controller. They
share the Unreal world through CarlaProjectAirSimGameMode. Every follow target
comes from the CARLA actor's live Unreal transform; Drone1 is moved only through
Project AirSim flight-control commands.
"""

from __future__ import annotations

import argparse
import asyncio
import importlib.util
import json
import math
import os
import sys
import time
from pathlib import Path


PLUGIN_DIR = Path(__file__).resolve().parents[1]
DEFAULT_CARLA_PYD = (
    PLUGIN_DIR
    / "Saved"
    / "CarlaPythonVs2026Build"
    / "Release"
    / "carla.cp311-win_amd64.pyd"
)
DEFAULT_PROJECT_AIRSIM_ROOT = Path(r"C:\CarlaAirsim\ProjectAirSim")
LIVE_STATUS_PATH = PLUGIN_DIR / "Saved" / "carla_projectairsim_live_status.json"
MAX_ROAD_HEIGHT_ERROR_M = 2.5
VIEWPORT_CAMERA_TOPIC = "/Sim/interactive/sensors/viewport_camera"


def load_carla_module() -> object:
    """Load the client extension built into this plugin, without pip-installing it."""
    pyd = Path(os.environ.get("CARLA_PYD", DEFAULT_CARLA_PYD))
    if not pyd.is_file():
        raise RuntimeError(
            f"CARLA client extension is missing: {pyd}. "
            "Run build_carla_python_client.cmd first."
        )
    spec = importlib.util.spec_from_file_location("carla", pyd)
    if spec is None or spec.loader is None:
        raise RuntimeError(f"Could not load CARLA extension: {pyd}")
    module = importlib.util.module_from_spec(spec)
    sys.modules["carla"] = module
    spec.loader.exec_module(module)
    return module


def location_to_ned(location: object) -> tuple[float, float, float]:
    """Convert the CARLA actor's Unreal transform to Project AirSim NED.

    Unreal stores the native actor location in centimetres, but CARLA's RPC
    snapshot converts it to metres before the Python API exposes it. Project
    AirSim also uses metres, with Z down, so only the Z sign changes here.
    Dividing this transform by 100 again makes the drone chase the map origin.
    """
    return (float(location.x), float(location.y), -float(location.z))


def location_to_unreal_cm(location: object) -> tuple[float, float, float]:
    """Reconstruct the native Unreal centimetre position for diagnostics."""
    return (
        float(location.x) * 100.0,
        float(location.y) * 100.0,
        float(location.z) * 100.0,
    )


def carla_velocity_to_ned(velocity: object) -> tuple[float, float, float]:
    """Convert CARLA's m/s X/Y/Z-up velocity to Project AirSim NED m/s."""
    return (float(velocity.x), float(velocity.y), -float(velocity.z))


def aim_overhead_view(client: object, car_location: object) -> None:
    north, east, down = location_to_ned(car_location)
    height_m, offset_m = 8.0, 4.0
    half_pitch = -0.5 * math.atan2(height_m, offset_m)
    client.publish(
        f"{VIEWPORT_CAMERA_TOPIC}/desired_pose",
        {
            "position": {"x": north - offset_m, "y": east, "z": down - height_m},
            "orientation": {"w": math.cos(half_pitch), "x": 0.0, "y": math.sin(half_pitch), "z": 0.0},
        },
    )


def follow_target(transform: object, trail_m: float, altitude_m: float) -> tuple[float, float, float]:
    north, east, down = location_to_ned(transform.location)
    yaw_rad = math.radians(transform.rotation.yaw)
    # CARLA's X-forward/Y-right map plane aligns with NED north/east.  Keep
    # the drone behind the car and altitude_m above it (negative NED down).
    return (
        north - trail_m * math.cos(yaw_rad),
        east - trail_m * math.sin(yaw_rad),
        down - altitude_m,
    )


def staging_point(
    transform: object, trail_m: float, altitude_m: float, offset_m: float = 15.0
) -> tuple[float, float, float]:
    """Return a safe airborne point farther behind the initial follow point.

    Starting the drone at the requested follow point made a healthy hovering
    drone appear not to move in a short test.  The staging point produces an
    observable first approach without changing the steady-state trail distance.
    """
    target = follow_target(transform, trail_m, altitude_m)
    yaw_rad = math.radians(transform.rotation.yaw)
    return (
        target[0] - offset_m * math.cos(yaw_rad),
        target[1] - offset_m * math.sin(yaw_rad),
        target[2],
    )


def vector_distance(a: tuple[float, float, float], b: tuple[float, float, float]) -> float:
    return math.sqrt(sum((left - right) ** 2 for left, right in zip(a, b)))


def horizontal_distance(
    a: tuple[float, float, float], b: tuple[float, float, float]
) -> float:
    return math.hypot(a[0] - b[0], a[1] - b[1])


def velocity_toward(
    position: tuple[float, float, float],
    target: tuple[float, float, float],
    target_velocity: tuple[float, float, float],
    maximum_speed_mps: float = 25.0,
    gain: float = 1.8,
) -> tuple[float, float, float]:
    """Make a bounded world-NED command with car-velocity feed-forward."""
    offset = tuple(target_value - current for target_value, current in zip(target, position))
    requested = tuple(
        feed_forward + gain * error
        for feed_forward, error in zip(target_velocity, offset)
    )
    requested_speed = math.sqrt(sum(value * value for value in requested))
    if requested_speed <= maximum_speed_mps:
        return requested
    scale = maximum_speed_mps / requested_speed
    return tuple(value * scale for value in requested)


def pose_to_ned(pose: object) -> tuple[float, float, float]:
    translation = pose["translation"]
    return (float(translation["x"]), float(translation["y"]), float(translation["z"]))


def road_height_error(world_map: object, carla: object, location: object) -> float:
    """Return vertical distance from the car to its nearest driving lane."""
    waypoint = world_map.get_waypoint(
        location,
        project_to_road=True,
        lane_type=carla.LaneType.Driving,
    )
    if waypoint is None:
        return math.inf
    return abs(float(location.z) - float(waypoint.transform.location.z))


def write_live_status(status: dict[str, object]) -> None:
    LIVE_STATUS_PATH.parent.mkdir(parents=True, exist_ok=True)
    temporary = LIVE_STATUS_PATH.with_suffix(".tmp")
    temporary.write_text(json.dumps(status, indent=2) + "\n", encoding="utf-8")
    temporary.replace(LIVE_STATUS_PATH)


def spawn_autopilot_vehicle(
    carla: object, carla_client: object, world: object, traffic_manager_port: int
) -> tuple[object, object, object, int]:
    """Spawn a hero vehicle over a driving lane and keep its TM client alive."""
    blueprints = world.get_blueprint_library().filter("vehicle.*")
    if not blueprints:
        raise RuntimeError("CARLA did not expose any vehicle blueprints")
    blueprint = next(
        (item for item in blueprints if item.id == "vehicle.tesla.model3"),
        blueprints[0],
    )
    if blueprint.has_attribute("role_name"):
        blueprint.set_attribute("role_name", "hero")

    traffic_manager = carla_client.get_trafficmanager(traffic_manager_port)
    world_map = world.get_map()
    for spawn_index, spawn in enumerate(world_map.get_spawn_points()[:24]):
        waypoint = world_map.get_waypoint(
            spawn.location,
            project_to_road=True,
            lane_type=carla.LaneType.Driving,
        )
        if waypoint is None:
            continue
        road_location = waypoint.transform.location
        safe_spawn = carla.Transform(
            carla.Location(
                x=float(spawn.location.x),
                y=float(spawn.location.y),
                z=max(float(spawn.location.z), float(road_location.z) + 0.75),
            ),
            spawn.rotation,
        )
        vehicle = world.try_spawn_actor(blueprint, safe_spawn)
        if vehicle is not None:
            vehicle.set_autopilot(True, traffic_manager.get_port())
            traffic_manager.vehicle_percentage_speed_difference(vehicle, -20.0)
            traffic_manager.distance_to_leading_vehicle(vehicle, 2.0)
            traffic_manager.ignore_lights_percentage(vehicle, 100.0)
            traffic_manager.auto_lane_change(vehicle, False)
            if hasattr(traffic_manager, "set_desired_speed"):
                traffic_manager.set_desired_speed(vehicle, 10.0)
            print(
                f"Spawned grounded CARLA autopilot target: id={vehicle.id}, "
                f"blueprint={blueprint.id}, spawn={spawn_index}, "
                f"Unreal cm={tuple(round(v, 1) for v in location_to_unreal_cm(safe_spawn.location))}",
                flush=True,
            )
            return vehicle, traffic_manager, safe_spawn, spawn_index
    raise RuntimeError("No grounded CARLA vehicle spawn point was free")


async def wait_for_grounded_autopilot(
    carla: object,
    world: object,
    vehicle: object,
    pas_client: object,
    timeout_seconds: float = 15.0,
) -> tuple[object, float]:
    """Require horizontal TM motion while the actor remains on a driving lane."""
    world_map = world.get_map()
    initial_transform = vehicle.get_transform()
    origin = location_to_ned(initial_transform.location)
    deadline = time.monotonic() + timeout_seconds
    maximum_ground_error = 0.0
    last_transform = initial_transform
    while time.monotonic() < deadline:
        aim_overhead_view(pas_client, last_transform.location)
        await asyncio.sleep(0.25)
        last_transform = vehicle.get_transform()
        error = road_height_error(world_map, carla, last_transform.location)
        maximum_ground_error = max(maximum_ground_error, error)
        if error > MAX_ROAD_HEIGHT_ERROR_M:
            raise AssertionError(
                "CARLA car left the road surface before following began: "
                f"road-height error={error:.2f} m, "
                f"Unreal cm={tuple(round(v, 1) for v in location_to_unreal_cm(last_transform.location))}"
            )
        if horizontal_distance(origin, location_to_ned(last_transform.location)) > 2.0:
            return last_transform, maximum_ground_error
    raise AssertionError(
        "CARLA Traffic Manager car stayed grounded but did not move horizontally"
    )


async def run_follow(
    host: str,
    port: int,
    traffic_manager_port: int,
    seconds: float,
    trail_m: float,
    altitude_m: float,
    drone_max_speed_mps: float,
    startup_wait: float,
    assert_follow: bool,
) -> dict[str, object]:
    carla = load_carla_module()
    project_airsim_root = Path(os.environ.get("PROJECT_AIRSIM_ROOT", DEFAULT_PROJECT_AIRSIM_ROOT))
    project_airsim_src = project_airsim_root / "client" / "python" / "projectairsim" / "src"
    startup_scene_path = PLUGIN_DIR / "Config" / "CarlaProjectAirSimDroneScene.json"
    if not project_airsim_src.is_dir() or not startup_scene_path.is_file():
        raise RuntimeError(
            "Project AirSim's client source or the adapter startup scene is unavailable"
        )
    sys.path.insert(0, str(project_airsim_src))
    from projectairsim import Drone, ProjectAirSimClient, World
    from projectairsim.types import Pose

    carla_client = carla.Client(host, port)
    carla_client.set_timeout(20.0)
    carla_world = carla_client.get_world()
    vehicle = None
    traffic_manager = None
    pas_client = None
    pas_world = None
    scene_paused = False
    viewport_enabled = False
    drone = None
    try:
        pas_client = ProjectAirSimClient()
        pas_client.connect()
        if startup_wait > 0.0:
            print(
                f"Waiting {startup_wait:.0f} s for Unreal's initial asset "
                "compilation before loading Drone1...",
                flush=True,
            )
            await asyncio.sleep(startup_wait)

        # Project AirSim reconfigures Unreal physics while loading a scene. Do
        # that before creating the CARLA physics actor, and keep Unreal paused
        # until both vehicles are placed and Drone1 is armed.
        pas_world = World.__new__(World)
        pas_world.client = pas_client
        pas_world.sim_config = json.loads(startup_scene_path.read_text(encoding="utf-8"))
        pas_world.sim_instance_idx = -1
        pas_world.parent_topic = "/Sim/SceneBasicDrone"
        pas_world.home_geo_point = pas_world.sim_config.get("home-geo-point")
        pas_world.sim_config["actors"][0]["origin"]["xyz"] = "0.0 0.0 -100.0"
        pas_world.sim_config["clock"]["pause-on-start"] = True
        scene_paused = True
        pas_world.load_scene(pas_world.sim_config, delay_after_load_sec=2.0)
        drone = Drone(pas_client, pas_world, "Drone1")

        vehicle, traffic_manager, spawn_transform, spawn_index = (
            spawn_autopilot_vehicle(
                carla, carla_client, carla_world, traffic_manager_port
            )
        )
        initial_spawn = staging_point(spawn_transform, trail_m, altitude_m)
        spawn_pose = Pose(
            {
                "frame_id": "DEFAULT_ID",
                "translation": {
                    "x": initial_spawn[0],
                    "y": initial_spawn[1],
                    "z": initial_spawn[2],
                },
                "rotation": {"w": 1.0, "x": 0.0, "y": 0.0, "z": 0.0},
            }
        )
        if not drone.set_pose(spawn_pose, reset_kinematics=True):
            raise RuntimeError(
                "Project AirSim rejected Drone1's staged Unreal-world pose"
            )
        if not drone.enable_api_control() or not drone.arm():
            raise RuntimeError("Project AirSim rejected API control or arming for Drone1")
        pas_world.resume()
        scene_paused = False
        pas_client.set_interactive_feature("viewport_camera", True)
        viewport_enabled = True
        # Set a 90-degree horizontal field of view for the native viewport.
        pas_client.publish(f"{VIEWPORT_CAMERA_TOPIC}/zoom", {"value": 0.5})

        initial_transform, startup_ground_error = await wait_for_grounded_autopilot(
            carla, carla_world, vehicle, pas_client
        )
        start_car = location_to_ned(initial_transform.location)
        initial_drone = pose_to_ned(drone.get_ground_truth_pose())
        print(
            f"Drone1 following CARLA actor {vehicle.id} at {trail_m:.1f} m "
            f"behind and {altitude_m:.1f} m above using Project AirSim velocity "
            "controls. Press Ctrl+C to stop.",
            flush=True,
        )

        samples: list[dict[str, float]] = []
        command_count = 0
        maximum_ground_error = startup_ground_error
        start_time = time.monotonic()
        last_status_time = start_time
        while seconds <= 0.0 or time.monotonic() - start_time < seconds:
            car_transform = vehicle.get_transform()
            car_location = car_transform.location
            aim_overhead_view(pas_client, car_location)
            current_ground_error = road_height_error(
                carla_world.get_map(), carla, car_location
            )
            maximum_ground_error = max(maximum_ground_error, current_ground_error)
            if current_ground_error > MAX_ROAD_HEIGHT_ERROR_M:
                raise AssertionError(
                    f"CARLA car fell away from the road: {current_ground_error:.2f} m"
                )
            target = follow_target(car_transform, trail_m, altitude_m)
            car_velocity_ned = carla_velocity_to_ned(vehicle.get_velocity())
            before_command = pose_to_ned(drone.get_ground_truth_pose())
            velocity = velocity_toward(
                before_command,
                target,
                car_velocity_ned,
                maximum_speed_mps=drone_max_speed_mps,
            )
            task = await drone.move_by_velocity_async(
                *velocity, duration=0.25
            )
            await task
            command_count += 1
            drone_ned = pose_to_ned(drone.get_ground_truth_pose())
            samples.append(
                {
                    "tracking_error_m": vector_distance(drone_ned, target),
                    "road_height_error_m": current_ground_error,
                    "car_north_m": float(car_location.x),
                    "car_east_m": float(car_location.y),
                    "drone_north_m": drone_ned[0],
                    "drone_east_m": drone_ned[1],
                }
            )
            if len(samples) > 120:
                samples.pop(0)
            if time.monotonic() - last_status_time >= 2.0:
                live_status = {
                    "state": "following",
                    "carla_actor_id": vehicle.id,
                    "carla_blueprint": vehicle.type_id,
                    "spawn_index": spawn_index,
                    "autopilot": True,
                    "source_transform": "CARLA world snapshot of Unreal actor",
                    "car_unreal_cm": [
                        round(value, 3)
                        for value in location_to_unreal_cm(car_location)
                    ],
                    "car_carla_m_xyz_up": [
                        round(float(car_location.x), 3),
                        round(float(car_location.y), 3),
                        round(float(car_location.z), 3),
                    ],
                    "drone_projectairsim_ned_m": [
                        round(value, 3) for value in drone_ned
                    ],
                    "target_projectairsim_ned_m": [
                        round(value, 3) for value in target
                    ],
                    "last_velocity_command_ned_mps": [
                        round(value, 3) for value in velocity
                    ],
                    "tracking_error_m": round(
                        samples[-1]["tracking_error_m"], 3
                    ),
                    "road_height_error_m": round(current_ground_error, 3),
                    "drone_api_control": True,
                    "drone_armed": True,
                    "drone_control_method": "move_by_velocity_async",
                    "command_count": command_count,
                    "updated_unix_seconds": time.time(),
                }
                write_live_status(live_status)
                print(
                    f"Following actor {vehicle.id}: error="
                    f"{samples[-1]['tracking_error_m']:.1f} m, "
                    f"road-height error={current_ground_error:.2f} m, "
                    f"commands={command_count}",
                    flush=True,
                )
                last_status_time = time.monotonic()

        if not samples:
            raise RuntimeError("Follow loop ended before Project AirSim returned a pose")

        end_car = location_to_ned(vehicle.get_transform().location)
        car_distance = horizontal_distance(start_car, end_car)
        last_drone = pose_to_ned(drone.get_ground_truth_pose())
        drone_distance = vector_distance(initial_drone, last_drone)
        trailing_errors = [sample["tracking_error_m"] for sample in samples[-5:]]
        metrics = {
            "duration_seconds": round(seconds, 2),
            "car_distance_m": round(car_distance, 3),
            "drone_distance_m": round(drone_distance, 3),
            "best_final_tracking_error_m": round(min(trailing_errors), 3),
            "mean_final_tracking_error_m": round(
                sum(trailing_errors) / len(trailing_errors), 3
            ),
            "maximum_road_height_error_m": round(maximum_ground_error, 3),
            "drone_velocity_command_count": command_count,
            "drone_control_method": "move_by_velocity_async",
            "car_transform_source": (
                "CARLA snapshot of Unreal actor; Python units are metres"
            ),
            "sample_count": len(samples),
            "initial_car_unreal_cm": [
                round(value, 3)
                for value in location_to_unreal_cm(initial_transform.location)
            ],
            "final_car_unreal_cm": [
                round(value, 3)
                for value in location_to_unreal_cm(vehicle.get_transform().location)
            ],
            "initial_drone_ned_m": [round(value, 3) for value in initial_drone],
            "final_drone_ned_m": [round(value, 3) for value in last_drone],
            "final_target_ned_m": [round(value, 3) for value in target],
        }
        (PLUGIN_DIR / "Saved" / "carla_projectairsim_follow_metrics.json").write_text(
            json.dumps(metrics, indent=2) + "\n", encoding="utf-8"
        )
        if assert_follow:
            if car_distance < 5.0:
                raise AssertionError(f"Autopilot car did not move enough ({car_distance:.2f} m)")
            if maximum_ground_error > MAX_ROAD_HEIGHT_ERROR_M:
                raise AssertionError(
                    "Autopilot car did not stay on the road "
                    f"({maximum_ground_error:.2f} m)"
                )
            if drone_distance < 2.0:
                raise AssertionError(f"Project AirSim drone did not move enough ({drone_distance:.2f} m)")
            if min(trailing_errors) > 8.0:
                raise AssertionError(f"Drone never converged on the moving CARLA target ({min(trailing_errors):.2f} m)")
        return {
            "status": "passed" if assert_follow else "completed",
            **metrics,
        }
    finally:
        if drone is not None:
            try:
                drone.cancel_last_task()
                drone.disarm()
                drone.disable_api_control()
            except Exception:
                pass
        if pas_client is not None:
            if scene_paused:
                try:
                    pas_world.resume()
                except Exception:
                    pass
            if viewport_enabled:
                try:
                    pas_client.set_interactive_feature("viewport_camera", False)
                except Exception:
                    pass
            pas_client.disconnect()
        if vehicle is not None:
            vehicle.destroy()


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--tm-port", type=int, default=8000)
    parser.add_argument(
        "--startup-wait", type=float, default=30.0,
        help="Seconds to let Unreal finish initial asset compilation before Drone1 loads (default: 30).",
    )
    parser.add_argument(
        "--assert-follow", action="store_true",
        help="For a finite run, fail unless the car and drone meet smoke-test motion thresholds.",
    )
    parser.add_argument(
        "--seconds", type=float, default=0.0,
        help="Follow duration; use 0 to follow until Ctrl+C (default: 0).",
    )
    parser.add_argument("--trail-m", type=float, default=8.0)
    parser.add_argument("--altitude-m", type=float, default=12.0)
    parser.add_argument(
        "--drone-max-speed-mps", type=float, default=25.0,
        help="Maximum Project AirSim velocity command (default: 25 m/s).",
    )
    args = parser.parse_args()
    result = asyncio.run(
        run_follow(
            args.host, args.port, args.tm_port,
            args.seconds, args.trail_m, args.altitude_m,
            args.drone_max_speed_mps, args.startup_wait,
            args.assert_follow,
        )
    )
    result_path = PLUGIN_DIR / "Saved" / "carla_projectairsim_follow_result.json"
    result_path.parent.mkdir(parents=True, exist_ok=True)
    result_path.write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(result, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
