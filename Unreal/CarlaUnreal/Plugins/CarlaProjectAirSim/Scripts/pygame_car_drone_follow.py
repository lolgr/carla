"""Drive a CARLA car from pygame while Drone1 follows directly above it.

This is a combined, single-process version of CARLA's ``manual_control.py``
and Project AirSim's ``keyboard_control.py`` patterns.  It opens two pygame
windows:

* ``CARLA car`` — an RGB chase camera attached to the spawned CARLA car.
* ``Drone1 follow`` — a downward-looking CARLA camera centered on the car, with a live
  overlay showing how closely the physical drone is following.

The car starts under manual CARLA control.  Its position is converted from
CARLA's serialized Unreal transform (metres, X/Y/Z-up) to Project AirSim NED, and Drone1
is loaded at that exact horizontal position, ``--altitude-m`` above it.  A
bounded proportional velocity controller then keeps the drone above the car.

Controls in either pygame window:
    W/S       throttle / brake
    A/D       steer left / right
    Space     hand brake
    R         toggle reverse
    P         toggle CARLA Traffic Manager autopilot (also available at start
              with --autopilot)
    Escape/Q  quit and remove the spawned CARLA actors

The following control uses Project AirSim's ``enable_api_control()``,
``arm()``, and ``move_by_velocity_async()`` methods from its keyboard-control
example.  It intentionally does not modify either upstream plugin.
"""

from __future__ import annotations

import argparse
import asyncio
import importlib.util
import json
import math
import os
import random
import sys
import threading
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import numpy as np
import pygame
from pygame._sdl2.video import Renderer, Texture, Window


PLUGIN_DIR = Path(__file__).resolve().parents[1]
DEFAULT_CARLA_PYD = (
    PLUGIN_DIR
    / "Saved"
    / "CarlaPythonVs2026Build"
    / "Release"
    / "carla.cp311-win_amd64.pyd"
)
DEFAULT_PROJECT_AIRSIM_ROOT = Path(r"C:\CarlaAirsim\ProjectAirSim")
DEFAULT_SCENE = PLUGIN_DIR / "Config" / "CarlaProjectAirSimDroneScene.json"


def load_carla_module() -> Any:
    """Load the CARLA extension built for the project Python interpreter."""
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


def carla_location_to_ned(location: Any) -> tuple[float, float, float]:
    """Convert CARLA's metre-valued Unreal actor transform to PAS NED."""
    return (float(location.x), float(location.y), -float(location.z))


def car_target_ned(transform: Any, altitude_m: float) -> tuple[float, float, float]:
    """Return the point immediately above the CARLA car in Project AirSim NED."""
    north, east, down = carla_location_to_ned(transform.location)
    return (north, east, down - altitude_m)


def pose_to_ned(pose: Any) -> tuple[float, float, float]:
    translation = pose["translation"]
    return (
        float(translation["x"]),
        float(translation["y"]),
        float(translation["z"]),
    )


def distance(left: tuple[float, float, float], right: tuple[float, float, float]) -> float:
    return math.sqrt(sum((a - b) ** 2 for a, b in zip(left, right)))


def velocity_toward(
    current: tuple[float, float, float],
    target: tuple[float, float, float],
    maximum_speed_mps: float,
    gain: float = 1.5,
) -> tuple[float, float, float]:
    """Return a bounded world-NED velocity that reduces position error."""
    error = tuple(target_value - current_value for target_value, current_value in zip(target, current))
    error_distance = distance(current, target)
    if error_distance < 0.08:
        return (0.0, 0.0, 0.0)
    speed = min(maximum_speed_mps, error_distance * gain)
    return tuple(speed * component / error_distance for component in error)


def actor_speed_mps(actor: Any) -> float:
    velocity = actor.get_velocity()
    return math.sqrt(velocity.x**2 + velocity.y**2 + velocity.z**2)


class LatestFrame:
    """Thread-safe storage for an image callback without blocking its sender."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._rgb: np.ndarray | None = None

    def set_carla_image(self, image: Any) -> None:
        raw = np.frombuffer(image.raw_data, dtype=np.uint8)
        raw = raw.reshape((image.height, image.width, 4))
        rgb = np.ascontiguousarray(raw[:, :, :3][:, :, ::-1])
        with self._lock:
            self._rgb = rgb

    def surface(self) -> pygame.Surface | None:
        with self._lock:
            if self._rgb is None:
                return None
            rgb = self._rgb.copy()
        return pygame.image.frombuffer(
            rgb.tobytes(), (rgb.shape[1], rgb.shape[0]), "RGB"
        ).copy()


@dataclass
class FollowStatus:
    car_id: int
    car_speed_mps: float = 0.0
    tracking_error_m: float | None = None
    autopilot: bool = False
    state: str = "Starting"


class CarKeyboardControl:
    """Small, focused equivalent of CARLA manual_control.py's key handling."""

    def __init__(
        self, carla: Any, carla_client: Any, vehicle: Any, traffic_manager_port: int
    ) -> None:
        self.carla = carla
        self.carla_client = carla_client
        self.vehicle = vehicle
        self.traffic_manager_port = traffic_manager_port
        self.traffic_manager: Any | None = None
        self.autopilot = False
        self.reverse = False
        self._steer = 0.0

    def toggle_autopilot(self) -> None:
        if self.traffic_manager is None:
            self.traffic_manager = self.carla_client.get_trafficmanager(
                self.traffic_manager_port
            )
        self.autopilot = not self.autopilot
        self.vehicle.set_autopilot(self.autopilot, self.traffic_manager.get_port())

    def set_autopilot(self, enabled: bool) -> None:
        if enabled != self.autopilot:
            self.toggle_autopilot()

    def apply_pressed_keys(self, milliseconds: int) -> None:
        if self.autopilot:
            return
        keys = pygame.key.get_pressed()
        control = self.carla.VehicleControl()
        control.reverse = self.reverse
        control.throttle = 0.7 if keys[pygame.K_w] or keys[pygame.K_UP] else 0.0
        control.brake = 1.0 if keys[pygame.K_s] or keys[pygame.K_DOWN] else 0.0
        control.hand_brake = bool(keys[pygame.K_SPACE])
        steer_delta = 0.0005 * milliseconds
        if keys[pygame.K_a] or keys[pygame.K_LEFT]:
            self._steer = max(-0.7, self._steer - steer_delta)
        elif keys[pygame.K_d] or keys[pygame.K_RIGHT]:
            self._steer = min(0.7, self._steer + steer_delta)
        else:
            self._steer = 0.0
        control.steer = round(self._steer, 3)
        self.vehicle.apply_control(control)


class DualPygameWindows:
    """One normal pygame display plus one SDL2-backed pygame window."""

    def __init__(self, width: int, height: int, overhead_enabled: bool) -> None:
        pygame.init()
        pygame.font.init()
        self.width = width
        self.height = height
        self.overhead_enabled = overhead_enabled
        self.car_surface = pygame.display.set_mode(
            (width, height), pygame.HWSURFACE | pygame.DOUBLEBUF
        )
        pygame.display.set_caption("CARLA car — WASD / arrows to drive")
        self.car_window = Window.from_display_module()
        self.car_window.title = "CARLA car — WASD / arrows to drive"
        self.drone_window = Window(
            "Project AirSim Drone1 — follows above CARLA car",
            size=(width, height),
        )
        self.drone_renderer = Renderer(self.drone_window)
        self.font = pygame.font.Font(None, 28)
        self.small_font = pygame.font.Font(None, 22)
        self.clock = pygame.time.Clock()

    def close_requested(self, controller: CarKeyboardControl) -> bool:
        for event in pygame.event.get():
            if event.type in (pygame.QUIT, getattr(pygame, "WINDOWCLOSE", pygame.QUIT)):
                return True
            if event.type == pygame.KEYDOWN:
                if event.key in (pygame.K_ESCAPE, pygame.K_q):
                    return True
                if event.key == pygame.K_r:
                    controller.reverse = not controller.reverse
                if event.key == pygame.K_p:
                    controller.toggle_autopilot()
        return False

    def render(
        self,
        car_frame: pygame.Surface | None,
        drone_frame: pygame.Surface | None,
        status: FollowStatus,
    ) -> None:
        self._render_car_window(car_frame, status)
        drone_surface = self._drone_surface(drone_frame, status)
        texture = Texture.from_surface(self.drone_renderer, drone_surface)
        self.drone_renderer.draw_color = (0, 0, 0, 255)
        self.drone_renderer.clear()
        self.drone_renderer.blit(
            texture, pygame.Rect(0, 0, self.width, self.height)
        )
        self.drone_renderer.present()

    def _render_car_window(
        self, car_frame: pygame.Surface | None, status: FollowStatus
    ) -> None:
        if car_frame is None:
            self.car_surface.fill((18, 24, 34))
            self._blit_text(self.car_surface, "Waiting for CARLA RGB camera…", 24, 30)
        else:
            self.car_surface.blit(
                pygame.transform.smoothscale(car_frame, (self.width, self.height)),
                (0, 0),
            )
        self._status_bar(self.car_surface, status, "CARLA car camera")
        pygame.display.flip()

    def _drone_surface(
        self, drone_frame: pygame.Surface | None, status: FollowStatus
    ) -> pygame.Surface:
        if drone_frame is None:
            surface = pygame.Surface((self.width, self.height))
            surface.fill((10, 20, 36))
            for offset in range(0, self.width, 40):
                pygame.draw.line(surface, (17, 42, 69), (offset, 0), (offset, self.height))
            for offset in range(0, self.height, 40):
                pygame.draw.line(surface, (17, 42, 69), (0, offset), (self.width, offset))
            if self.overhead_enabled:
                self._blit_text(surface, "Waiting for the overhead camera…", 24, 42)
        else:
            surface = pygame.transform.smoothscale(drone_frame, (self.width, self.height))
        overlay = pygame.Surface((self.width, 30), pygame.SRCALPHA)
        overlay.fill((0, 0, 0, 160))
        error = status.tracking_error_m
        telemetry = "Drone1 tracking" if error is None else f"Drone1 error {error:.2f} m"
        self._blit_text(overlay, telemetry, 10, 7)
        surface.blit(overlay, (0, 0))
        return surface

    def _status_bar(self, surface: pygame.Surface, status: FollowStatus, title: str) -> None:
        overlay = pygame.Surface((self.width, 106), pygame.SRCALPHA)
        overlay.fill((0, 0, 0, 160))
        surface.blit(overlay, (0, 0))
        error = "--" if status.tracking_error_m is None else f"{status.tracking_error_m:.2f} m"
        self._blit_text(surface, title, 14, 12, color=(255, 255, 255), font=self.font)
        self._blit_text(
            surface,
            f"CARLA actor {status.car_id}  speed {status.car_speed_mps:.1f} m/s  "
            f"tracking error {error}",
            14,
            46,
            color=(220, 240, 255),
        )
        mode = "Traffic Manager autopilot" if status.autopilot else "Manual car control"
        self._blit_text(
            surface,
            f"{mode} | {status.state} | P toggles autopilot | Esc/Q quits",
            14,
            76,
            color=(185, 220, 185),
        )

    def _blit_text(
        self,
        surface: pygame.Surface,
        text: str,
        x: int,
        y: int,
        color: tuple[int, int, int] = (255, 255, 255),
        font: pygame.font.Font | None = None,
    ) -> None:
        surface.blit((font or self.small_font).render(text, True, color), (x, y))

    def quit(self) -> None:
        self.drone_renderer = None  # type: ignore[assignment]
        self.drone_window.destroy()
        pygame.quit()


def spawn_car(carla: Any, world: Any) -> tuple[Any, Any]:
    blueprints = world.get_blueprint_library().filter("vehicle.*")
    if not blueprints:
        raise RuntimeError("CARLA did not expose any vehicle blueprints")
    blueprint = next(
        (item for item in blueprints if item.id == "vehicle.tesla.model3"),
        blueprints[0],
    )
    if blueprint.has_attribute("role_name"):
        blueprint.set_attribute("role_name", "hero")
    for spawn_index, transform in enumerate(world.get_map().get_spawn_points()):
        waypoint = world.get_map().get_waypoint(
            transform.location,
            project_to_road=True,
            lane_type=carla.LaneType.Driving,
        )
        if waypoint is None:
            continue
        safe_transform = carla.Transform(
            carla.Location(
                x=float(transform.location.x),
                y=float(transform.location.y),
                z=max(
                    float(transform.location.z),
                    float(waypoint.transform.location.z) + 0.75,
                ),
            ),
            transform.rotation,
        )
        vehicle = world.try_spawn_actor(blueprint, safe_transform)
        if vehicle is not None:
            print(
                f"Spawned CARLA car id={vehicle.id}, blueprint={blueprint.id}, "
                f"spawn={spawn_index}",
                flush=True,
            )
            return vehicle, safe_transform
    raise RuntimeError("No CARLA vehicle spawn point was free")


def spawn_car_camera(
    carla: Any,
    world: Any,
    vehicle: Any,
    width: int,
    height: int,
    sink: LatestFrame,
    overhead: bool = False,
) -> Any:
    camera_bp = world.get_blueprint_library().find("sensor.camera.rgb")
    camera_bp.set_attribute("image_size_x", str(width))
    camera_bp.set_attribute("image_size_y", str(height))
    camera_bp.set_attribute("fov", "100")
    if not overhead:
        transform = carla.Transform(
            carla.Location(x=-8.0, z=3.5), carla.Rotation(pitch=-12.0)
        )
        attachment = carla.AttachmentType.SpringArmGhost
    else:
        transform = overhead_camera_transform(carla, vehicle.bounding_box, width, height)
        attachment = carla.AttachmentType.Rigid
    camera = world.spawn_actor(
        camera_bp, transform, attach_to=vehicle, attachment_type=attachment
    )
    try:
        camera.listen(sink.set_carla_image)
    except Exception:
        camera.destroy()
        raise
    return camera


def overhead_camera_transform(carla: Any, box: Any, width: int, height: int) -> Any:
    # Stay below and offset from Drone1's nominal flight path. CARLA's FOV is
    # horizontal, so use the narrower image axis to fit the entire car.
    radius = math.hypot(box.extent.x, box.extent.y, box.extent.z)
    half_fov_tan = math.tan(math.radians(50)) * min(1.0, height / width)
    height_m = max(8.0, radius * (1.0 + 1.1 / half_fov_tan))
    trail_m = 4.0
    return carla.Transform(
        carla.Location(
            x=box.location.x - trail_m,
            y=box.location.y,
            z=box.location.z + height_m,
        ),
        carla.Rotation(pitch=-math.degrees(math.atan2(height_m, trail_m))),
    )


def spawn_walkers(
    carla: Any,
    world: Any,
    origin: Any,
    count: int,
    walkers: list[Any],
    controllers: list[Any],
) -> None:
    library = world.get_blueprint_library()
    blueprints = library.filter("walker.pedestrian.*")
    if not blueprints:
        raise RuntimeError("CARLA did not expose any pedestrian blueprints")
    controller_bp = library.find("controller.ai.walker")
    candidates = []
    for _ in range(max(1600, count * 20)):
        point = world.get_random_location_from_navigation()
        if point is None:
            break
        candidates.append(point)
    if not candidates:
        raise RuntimeError("The loaded CARLA map has no pedestrian navigation points")

    candidates.sort(key=lambda point: point.distance(origin))
    for point in candidates:
        if len(walkers) >= count:
            break
        blueprint = random.choice(blueprints)
        spawn = carla.Transform(carla.Location(x=point.x, y=point.y, z=point.z + 2.0))
        walker = world.try_spawn_actor(blueprint, spawn)
        if walker is None:
            continue
        walkers.append(walker)
        controller = world.try_spawn_actor(controller_bp, carla.Transform(), attach_to=walker)
        if controller is None:
            walker.destroy()
            walkers.pop()
            continue
        controllers.append(controller)

    if not controllers:
        raise RuntimeError("No CARLA pedestrians could be spawned")


def start_walkers(world: Any, controllers: list[Any]) -> None:
    # Wait for the server to register the actors. The follow script observes
    # the existing clock, including when another client owns a sync world.
    world.wait_for_tick()
    for controller in controllers:
        controller.start()
        destination = world.get_random_location_from_navigation()
        if destination is not None:
            controller.go_to_location(destination)
        controller.set_max_speed(random.uniform(1.0, 1.8))


def make_pas_world(client: Any, scene_config: dict[str, Any]) -> Any:
    """Build the lightweight World wrapper used by the adapter follow script."""
    from projectairsim import World

    world = World.__new__(World)
    world.client = client
    world.sim_config = scene_config
    world.sim_instance_idx = -1
    world.parent_topic = "/Sim/SceneBasicDrone"
    world.home_geo_point = scene_config.get("home-geo-point")
    return world


async def run(args: argparse.Namespace) -> None:
    carla = load_carla_module()
    project_airsim_root = Path(os.environ.get("PROJECT_AIRSIM_ROOT", DEFAULT_PROJECT_AIRSIM_ROOT))
    project_airsim_src = project_airsim_root / "client" / "python" / "projectairsim" / "src"
    if not project_airsim_src.is_dir():
        raise RuntimeError(f"Project AirSim client source is unavailable: {project_airsim_src}")
    if not DEFAULT_SCENE.is_file():
        raise RuntimeError(f"Adapter Drone1 scene is unavailable: {DEFAULT_SCENE}")
    sys.path.insert(0, str(project_airsim_src))
    from projectairsim import Drone, ProjectAirSimClient
    from projectairsim.types import Pose

    carla_client = carla.Client(args.host, args.port)
    carla_client.set_timeout(20.0)
    carla_world = carla_client.get_world()
    vehicle = None
    cameras = []
    walkers = []
    walker_controllers = []
    pas_client = None
    pas_world = None
    scene_paused = False
    drone = None
    windows = None
    try:
        pas_client = ProjectAirSimClient(
            address=args.pas_host,
            port_topics=args.topics_port,
            port_services=args.services_port,
        )
        pas_client.connect()
        if args.startup_wait > 0:
            print(
                f"Waiting {args.startup_wait:.0f} s for Unreal's Project AirSim assets...",
                flush=True,
            )
            await asyncio.sleep(args.startup_wait)

        scene = json.loads(DEFAULT_SCENE.read_text(encoding="utf-8"))
        # Load Drone1 before creating any CARLA physics actor.  Loading a PAS
        # scene reconfigures Unreal physics and can otherwise make a vehicle
        # that was already spawned lose its road collision for a few frames.
        # The clock stays paused, so this airborne staging position is never
        # simulated; SetPose below moves Drone1 exactly above the final car
        # before the scene is resumed.
        scene["actors"][0]["origin"]["xyz"] = "0.0 0.0 -100.0"
        # The scene starts paused while Drone1 and sensor meshes are created;
        # resume only after it is armed to avoid an unarmed physics fall.
        scene["clock"]["pause-on-start"] = True
        pas_world = make_pas_world(pas_client, scene)
        scene_paused = True
        pas_world.load_scene(scene, delay_after_load_sec=2.0)
        drone = Drone(pas_client, pas_world, "Drone1")

        vehicle, spawn_transform = spawn_car(carla, carla_world)
        controller = CarKeyboardControl(carla, carla_client, vehicle, args.tm_port)
        car_frame = LatestFrame()
        drone_frame = LatestFrame()
        cameras.append(spawn_car_camera(
            carla, carla_world, vehicle, args.width, args.height, car_frame
        ))
        if args.drone_camera:
            cameras.append(spawn_car_camera(
                carla, carla_world, vehicle, args.width, args.height, drone_frame,
                overhead=True,
            ))
        windows = DualPygameWindows(args.width, args.height, args.drone_camera)
        status = FollowStatus(car_id=vehicle.id)
        if args.walkers:
            spawn_walkers(
                carla, carla_world, spawn_transform.location, args.walkers,
                walkers, walker_controllers,
            )

        # The paused world has not published a snapshot of the new actor yet.
        target = car_target_ned(spawn_transform, args.altitude_m)
        spawn_pose = Pose(
            {
                "frame_id": "DEFAULT_ID",
                "translation": {"x": target[0], "y": target[1], "z": target[2]},
                "rotation": {"w": 1.0, "x": 0.0, "y": 0.0, "z": 0.0},
            }
        )
        if not drone.set_pose(spawn_pose, reset_kinematics=True):
            raise RuntimeError("Project AirSim rejected Drone1's position above the CARLA car")

        if not drone.enable_api_control() or not drone.arm():
            raise RuntimeError("Project AirSim rejected API control or arming for Drone1")
        pas_world.resume()
        scene_paused = False
        if walker_controllers:
            # Keep the just-armed drone in a hover while CARLA starts the crowd.
            hover = await drone.move_by_velocity_async(0.0, 0.0, 0.0, duration=2.0)
            start_walkers(carla_world, walker_controllers)
            await hover
            print(f"Spawned {len(walkers)}/{args.walkers} walking pedestrians.", flush=True)
        controller.set_autopilot(args.autopilot)

        print(
            f"Drone1 spawned over CARLA car {vehicle.id} at {args.altitude_m:.1f} m. "
            "Use either pygame window for controls.",
            flush=True,
        )
        status.state = "Following car overhead"
        world_map = carla_world.get_map()
        follow_started = time.monotonic()
        while True:
            if args.seconds > 0 and time.monotonic() - follow_started >= args.seconds:
                status.state = "Finite run complete"
                windows.render(car_frame.surface(), drone_frame.surface(), status)
                break
            elapsed_ms = windows.clock.tick(args.fps)
            if windows.close_requested(controller):
                break
            controller.apply_pressed_keys(elapsed_ms)
            if walker_controllers:
                # CARLA advances client-side walker navigation in wait_for_tick.
                carla_world.wait_for_tick()
            car_transform = vehicle.get_transform()
            waypoint = world_map.get_waypoint(
                car_transform.location,
                project_to_road=True,
                lane_type=carla.LaneType.Driving,
            )
            if waypoint is None or abs(
                float(car_transform.location.z)
                - float(waypoint.transform.location.z)
            ) > 2.5:
                raise RuntimeError("CARLA car left the driving surface")
            target = car_target_ned(car_transform, args.altitude_m)
            drone_ned = pose_to_ned(drone.get_ground_truth_pose())
            velocity = velocity_toward(
                drone_ned, target, args.drone_max_speed_mps
            )
            command = await drone.move_by_velocity_async(*velocity, duration=0.2)
            await command
            drone_ned = pose_to_ned(drone.get_ground_truth_pose())
            status.car_speed_mps = actor_speed_mps(vehicle)
            status.tracking_error_m = distance(drone_ned, target)
            status.autopilot = controller.autopilot
            windows.render(car_frame.surface(), drone_frame.surface(), status)
            await asyncio.sleep(0)
    finally:
        for camera in cameras:
            try:
                camera.stop()
            except RuntimeError:
                pass
        for walker_controller in walker_controllers:
            try:
                walker_controller.stop()
            except RuntimeError:
                pass
        for actor in cameras + walker_controllers + walkers:
            try:
                actor.destroy()
            except RuntimeError:
                pass
        if drone is not None:
            try:
                drone.cancel_last_task()
                drone.disarm()
                drone.disable_api_control()
            except Exception:
                pass
        if scene_paused:
            try:
                pas_world.resume()
            except Exception:
                pass
        if pas_client is not None:
            pas_client.disconnect()
        if vehicle is not None:
            vehicle.destroy()
        if windows is not None:
            windows.quit()


def parse_args(default_walkers: int = 0) -> argparse.Namespace:
    description = "Drive a CARLA car while Drone1 follows above it."
    if default_walkers:
        description += " Pedestrians wander on the map's navigation mesh."
    parser = argparse.ArgumentParser(description=description)
    parser.add_argument("--host", default="127.0.0.1", help="CARLA RPC host")
    parser.add_argument("--port", type=int, default=2000, help="CARLA RPC port")
    parser.add_argument("--tm-port", type=int, default=8000, help="CARLA Traffic Manager port")
    parser.add_argument("--autopilot", action="store_true", help="Start the CARLA car on Traffic Manager autopilot")
    parser.add_argument("--pas-host", default="127.0.0.1", help="Project AirSim host")
    parser.add_argument("--topics-port", type=int, default=8989, help="Project AirSim topic port")
    parser.add_argument("--services-port", type=int, default=8990, help="Project AirSim services port")
    parser.add_argument("--startup-wait", type=float, default=30.0, help="Seconds to wait for PAS assets after a fresh Unreal start")
    parser.add_argument("--altitude-m", type=float, default=12.0, help="Drone height directly above the car")
    parser.add_argument("--drone-max-speed-mps", type=float, default=10.0, help="Maximum Drone1 follow speed")
    parser.add_argument("--res", default="960x540", help="Resolution for each pygame window, e.g. 1280x720")
    parser.add_argument("--fps", type=int, default=30, help="Pygame UI update rate")
    parser.add_argument("--seconds", type=float, default=0.0, help="Follow duration; 0 keeps both pygame windows open until Esc/Q")
    parser.add_argument("--no-drone-camera", action="store_false", dest="drone_camera", help="Show telemetry without the overhead camera")
    parser.add_argument("--walkers", type=int, default=default_walkers, help="Number of walking pedestrians (default: %(default)s)")
    args = parser.parse_args()
    try:
        args.width, args.height = (int(value) for value in args.res.lower().split("x", 1))
    except ValueError as error:
        parser.error(f"--res must be WIDTHxHEIGHT: {error}")
    if args.width < 160 or args.height < 120:
        parser.error("--res must be at least 160x120")
    if args.walkers < 0:
        parser.error("--walkers cannot be negative")
    if args.altitude_m <= 0 or args.drone_max_speed_mps <= 0 or args.fps <= 0 or args.seconds < 0:
        parser.error("altitude, maximum speed, and FPS must be positive; seconds cannot be negative")
    return args


def main(default_walkers: int = 0) -> int:
    try:
        asyncio.run(run(parse_args(default_walkers)))
    except KeyboardInterrupt:
        print("Stopped by user.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
