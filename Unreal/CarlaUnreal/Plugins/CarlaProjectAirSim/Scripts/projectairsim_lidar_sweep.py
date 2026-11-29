"""Fly a fleet of Project AirSim drones over the active CARLA map and save LiDAR scans."""

import argparse
import asyncio
from contextlib import ExitStack
import json
import math
from pathlib import Path
from queue import Full, Queue
import shutil
from tempfile import TemporaryFile, mkdtemp
from threading import Lock, Thread
import time

import numpy as np

from pas_sensor_scene import (
    LIDAR_ID, PLUGIN_DIR, add_connection_options, connect_carla, lidar_config,
    load_scene, make_pas_client, make_scene, positive_float,
)


def survey_area(carla, world, road_map, requested_bounds, clearance, range_override):
    roads = [waypoint.transform.location for waypoint in road_map.generate_waypoints(5.0)]
    if not roads:
        raise RuntimeError("The active CARLA map has no drivable waypoints.")
    bounds = requested_bounds or (min(p.x for p in roads), max(p.x for p in roads),
                                  min(p.y for p in roads), max(p.y for p in roads))
    x_min, x_max, y_min, y_max = bounds
    elevations = [p.z for p in roads if x_min <= p.x <= x_max and y_min <= p.y <= y_max]
    if not elevations:
        raise RuntimeError("The survey bounds contain no sampled driving lanes.")

    highest = max(elevations)
    identity = carla.Transform()
    for building in world.get_level_bbs(carla.CityObjectLabel.Buildings):
        vertices = building.get_world_vertices(identity)
        if (max(v.x for v in vertices) >= x_min and min(v.x for v in vertices) <= x_max
                and max(v.y for v in vertices) >= y_min and min(v.y for v in vertices) <= y_max):
            highest = max(highest, max(v.z for v in vertices))
    flight_z = highest + clearance
    range_m = range_override or max(110, math.ceil(flight_z - min(elevations) + 30))
    return bounds, flight_z, range_m


def make_routes(bounds, flight_z, count, spacing):
    x_min, x_max, y_min, y_max = bounds
    along_x = x_max - x_min >= y_max - y_min
    start, finish, cross_min, cross_max = (
        bounds if along_x else (y_min, y_max, x_min, x_max)
    )
    width = cross_max - cross_min
    if width <= 0 or finish <= start:
        raise ValueError("The survey needs positive width and length.")
    lanes = max(count, math.ceil(width / spacing))
    lane_width = width / lanes
    if count > 1 and lane_width < 6:
        raise ValueError("The survey lanes are less than 6 m apart. Use fewer drones, "
                         "increase lane spacing, or enlarge the bounds.")

    routes = {}
    for drone_index in range(count):
        route = []
        first, last = drone_index * lanes // count, (drone_index + 1) * lanes // count
        for index, lane in enumerate(range(first, last)):
            cross = cross_min + (lane + 0.5) * lane_width
            along = (start, finish) if index % 2 == 0 else (finish, start)
            for value in along:
                route.append((value, cross, -flight_z) if along_x else (cross, value, -flight_z))
        routes[f"SurveyDrone{drone_index + 1:02d}"] = route
    return routes


def carla_points(message):
    """Transform sensor-local points using the LiDAR pose from the same frame."""
    points = np.asarray(message["point_cloud"], dtype=np.float64).reshape(-1, 3)
    points = points[np.isfinite(points).all(axis=1)]
    if not points.size:
        return points.astype("<f4")
    pose = message["pose"]
    rotation = pose["orientation"]
    quaternion = np.array([rotation[key] for key in "wxyz"], dtype=np.float64)
    norm = np.linalg.norm(quaternion)
    position = np.array([pose["position"][axis] for axis in "xyz"], dtype=np.float64)
    if not np.isfinite(norm) or norm == 0 or not np.isfinite(position).all():
        raise ValueError("Invalid LiDAR frame pose")
    scalar, vector = quaternion[0] / norm, quaternion[1:] / norm
    twice_cross = 2 * np.cross(vector, points)
    points += scalar * twice_cross + np.cross(vector, twice_cross) + position
    points[:, 2] *= -1  # Project AirSim NED to CARLA Z-up, both already in metres.
    return points.astype("<f4")


def write_ply(path, bodies, point_count):
    header = ("ply\nformat binary_little_endian 1.0\n"
              "comment CARLA world coordinates in metres (Z up)\n"
              f"element vertex {point_count}\n"
              "property float x\nproperty float y\nproperty float z\nend_header\n")
    staged = path.with_suffix(".ply.part")
    with staged.open("wb") as file:
        file.write(header.encode("ascii"))
        for body in bodies:
            body.seek(0)
            shutil.copyfileobj(body, file, length=1024 * 1024)
    staged.replace(path)


class Capture:
    def __init__(self, output, names, files):
        self.queue = Queue(maxsize=max(96, 8 * len(names)))
        self.lock = Lock()
        self.recording = set(names)
        self.error = None
        self.bodies = {name: files.enter_context(TemporaryFile(dir=output)) for name in names}
        self.stats = {name: {"frames": 0, "points": 0, "dropped": 0} for name in names}
        self.writer = Thread(target=self.write_frames, name="LiDAR recorder")
        self.writer.start()

    def receive(self, name, message):
        with self.lock:
            if name in self.recording and self.error is None:
                try:
                    self.queue.put_nowait((name, message))
                except Full:
                    self.stats[name]["dropped"] += 1

    def stop_drone(self, name):
        with self.lock:
            self.recording.discard(name)

    def write_frames(self):
        try:
            while (frame := self.queue.get()) is not None:
                name, message = frame
                points = carla_points(message)
                self.bodies[name].write(points.tobytes())
                self.stats[name]["frames"] += 1
                self.stats[name]["points"] += len(points)
        except Exception as error:
            self.error = error

    def finish(self, output):
        with self.lock:
            self.recording.clear()
        while self.writer.is_alive():
            try:
                self.queue.put(None, timeout=0.1)
                break
            except Full:
                continue
        self.writer.join()
        total = sum(stats["points"] for stats in self.stats.values())
        for name, body in self.bodies.items():
            write_ply(output / f"{name}.ply", [body], self.stats[name]["points"])
        write_ply(output / "city_sweep.ply", self.bodies.values(), total)
        return total


async def fly_route(drone, route, speed, capture, completed):
    for start, goal in zip(route, route[1:]):
        distance = math.dist(start, goal)
        # Keep each RPC within its timeout even on very large maps.
        segments = max(1, math.ceil(distance / (speed * 45)))
        for step in range(1, segments + 1):
            point = tuple(a + (b - a) * step / segments for a, b in zip(start, goal))
            timeout = 15 + 2 * distance / (speed * segments)
            command = await drone.move_to_position_async(*point, velocity=speed, timeout_sec=timeout)
            if not await command:
                raise RuntimeError(f"{drone.name} could not reach ({point[0]:.1f}, {point[1]:.1f}).")
        completed[drone.name] += 1
    # Avoid writing repeated scans while the drone holds its final setpoint.
    capture.stop_drone(drone.name)


async def record_flight(world, drones, routes, capture, speed, completed):
    world.resume()
    async with asyncio.TaskGroup() as tasks:
        flights = [tasks.create_task(fly_route(drone, routes[name], speed, capture, completed))
                   for name, drone in drones.items()]
        last_status = 0.0
        while not all(flight.done() for flight in flights):
            if capture.error is not None:
                raise RuntimeError("The LiDAR recorder stopped writing frames.") from capture.error
            now = time.monotonic()
            if now - last_status >= 5:
                done = sum(completed.values())
                legs = sum(len(route) - 1 for route in routes.values())
                points = sum(stats["points"] for stats in capture.stats.values())
                print(f"{done}/{legs} flight legs complete · {points:,} LiDAR points", flush=True)
                last_status = now
            await asyncio.sleep(0.1)


def run(args):
    carla, carla_world = connect_carla(args)
    road_map = carla_world.get_map()
    bounds, flight_z, range_m = survey_area(carla, carla_world, road_map, args.bounds,
                                            args.altitude, args.range)
    routes = make_routes(bounds, flight_z, args.drones, args.lane_spacing)
    print(f"{road_map.name}: {len(routes)} drones at CARLA Z={flight_z:.1f} m, "
          f"LiDAR range {range_m:g} m, bounds {', '.join(f'{v:.1f}' for v in bounds)}", flush=True)
    if args.plan:
        for name, route in routes.items():
            print(f"{name}: {len(route) - 1} legs, {sum(math.dist(a, b) for a, b in zip(route, route[1:])):.1f} m")
        return

    args.output.mkdir(parents=True, exist_ok=True)
    output = Path(mkdtemp(prefix="survey-", dir=args.output))
    print(f"Saving LiDAR to {output}", flush=True)
    completed = dict.fromkeys(routes, 0)
    with ExitStack() as files:
        client = make_pas_client(args)
        from projectairsim import Drone

        positions = {name: route[0] for name, route in routes.items()}
        scene = make_scene("LidarSurvey", positions, [lidar_config(range_m, args.points_per_second)])
        scene_requested = False
        outcome = "failed"
        capture = Capture(output, routes, files)
        try:
            client.connect()
            if args.startup_wait:
                time.sleep(args.startup_wait)
            scene_requested = True
            world = load_scene(client, scene)
            drones = {}
            for name in routes:
                drone = Drone(client, world, name)
                lidar_topic = drone.sensors[LIDAR_ID]["lidar"]
                if lidar_topic not in client.topics:
                    raise RuntimeError(f"No LiDAR topic was advertised for {name}.")
                client.subscribe(lidar_topic, lambda _, data, name=name: capture.receive(name, data))
                if not drone.enable_api_control() or not drone.arm():
                    raise RuntimeError(f"Project AirSim rejected API control or arming for {name}.")
                drones[name] = drone

            asyncio.run(record_flight(world, drones, routes, capture, args.speed, completed))
            outcome = "complete"
        except KeyboardInterrupt:
            outcome = "interrupted"
        finally:
            try:
                total = capture.finish(output)
                missing = [name for name, stats in capture.stats.items() if stats["points"] == 0]
                if outcome == "complete" and (missing or capture.error is not None):
                    outcome = "failed"
                manifest = {
                    "status": outcome, "map": road_map.name, "bounds": bounds,
                    "flight_z_m": flight_z, "lidar_range_m": range_m,
                    "point_frame": "CARLA world XYZ metres, Z up",
                    "drones": {name: {**capture.stats[name], "completed_legs": completed[name],
                                      "route_ned_m": route} for name, route in routes.items()},
                }
                (output / "survey.json").write_text(json.dumps(manifest, indent=2), encoding="utf-8")
                print(f"Saved {total:,} points to {output / 'city_sweep.ply'} ({outcome}).", flush=True)
                dropped = sum(stats["dropped"] for stats in capture.stats.values())
                if dropped:
                    print(f"Recorder queue filled and dropped {dropped:,} LiDAR frames.", flush=True)
            finally:
                try:
                    if scene_requested and client.state:
                        # Remove the survey drones and start an unpaused, empty scene.
                        load_scene(client, make_scene("LidarSurveyFinished", {}, [], fixed=True))
                finally:
                    client.disconnect()
        if outcome == "failed":
            if capture.error is not None:
                raise RuntimeError("The LiDAR recorder stopped writing frames.") from capture.error
            raise RuntimeError(f"No LiDAR points received from {', '.join(missing)}.")
        if outcome == "interrupted":
            raise SystemExit(130)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    add_connection_options(parser)
    parser.add_argument("--drones", type=int, default=6, help="Number of concurrent drones (1–32)")
    parser.add_argument("--bounds", type=float, nargs=4, metavar=("X_MIN", "X_MAX", "Y_MIN", "Y_MAX"),
                        help="Survey rectangle in CARLA metres. Default is the drivable area.")
    parser.add_argument("--altitude", type=positive_float, default=15,
                        help="Cruise clearance above the highest sampled road or building in metres")
    parser.add_argument("--lane-spacing", type=positive_float, default=30, help="Maximum lane spacing in metres")
    parser.add_argument("--speed", type=positive_float, default=8, help="Drone cruise speed in m/s")
    parser.add_argument("--range", type=positive_float, help="LiDAR range in metres. Default is based on flight altitude.")
    parser.add_argument("--points-per-second", type=int, default=16000, help="LiDAR rays per second per drone")
    parser.add_argument("--output", type=Path, default=PLUGIN_DIR / "Saved" / "LidarSweeps",
                        help="Directory for new survey runs")
    parser.add_argument("--plan", action="store_true", help="Show the route plan without changing the scene")
    args = parser.parse_args()
    if not 1 <= args.drones <= 32:
        parser.error("--drones must be between 1 and 32")
    if args.points_per_second < 80:
        parser.error("--points-per-second must be at least 80")
    if not math.isfinite(args.startup_wait) or args.startup_wait < 0:
        parser.error("--startup-wait must be finite and nonnegative")
    if args.bounds and (not all(map(math.isfinite, args.bounds))
                        or args.bounds[0] >= args.bounds[1] or args.bounds[2] >= args.bounds[3]):
        parser.error("--bounds requires finite coordinates with each minimum below its maximum")
    run(args)


if __name__ == "__main__":
    main()
