"""Browse live Project AirSim sensor feeds from the combined CARLA server."""

import argparse
from collections.abc import Mapping
import math
from threading import Lock
import time

from pas_sensor_scene import (
    add_connection_options, connect_carla, lidar_config, load_scene, make_pas_client,
    make_scene, positive_float,
)


CAMERAS = {
    "scene_camera": "RGB",
    "depth_planar_camera": "Planar depth",
    "depth_camera": "Perspective depth",
    "segmentation_camera": "Segmentation",
    "depth_vis_camera": "Depth visualization",
    "disparity_normalized_camera": "Disparity",
    "surface_normals_camera": "Surface normals",
}
NAMES = {
    **CAMERAS,
    "lidar": "LiDAR",
    "radar_detections": "Radar detections",
    "radar_tracks": "Radar tracks",
    "distance_sensor": "Distance",
    "imu_kinematics": "IMU",
    "gps": "GPS",
    "airspeed": "Airspeed",
    "barometer": "Barometer",
    "magnetometer": "Magnetometer",
    "battery": "Battery",
}
PRIORITY = {name: index for index, name in enumerate(NAMES)}
PANEL = (23, 31, 42)
TEXT = (220, 232, 243)
MUTED = (149, 168, 189)
ACCENT = (100, 220, 203)


def demo_sensors():
    def sensor(sensor_id, kind, **settings):
        return {"id": sensor_id, "type": kind, "enabled": True,
                "parent-link": "Frame", **settings}

    return [
        sensor("SurveyCamera", "camera", **{
            "origin": {"xyz": "0.4 0 0.1", "rpy-deg": "0 -40 0"},
            "capture-interval": 0.2,
            "capture-settings": [
                {"image-type": image_type, "width": 400, "height": 224,
                 "fov-degrees": 90, "capture-enabled": True,
                 "streaming-enabled": False, "pixels-as-float": image_type in (1, 2),
                 "compress": False}
                for image_type in range(len(CAMERAS))
            ],
        }),
        lidar_config(100, 16000),
        sensor("Radar", "radar", **{
            "origin": {"xyz": "0.6 0 0.1", "rpy-deg": "0 -20 0"},
            "fov": {"azimuth-min": -0.78, "azimuth-max": 0.78,
                    "elevation-min": -0.52, "elevation-max": 0.52,
                    "azimuth-resolution": 0.05, "elevation-resolution": 0.05},
            "range-max": 100, "range-resolution": 1,
            "velocity-max": 50, "velocity-resolution": 1,
            "detection-interval": 0.2, "track-interval": 0.2,
            "draw-debug-points": False,
        }),
        sensor("IMU", "imu", accelerometer={}, gyroscope={}),
        sensor("GPS", "gps"),
        sensor("Airspeed", "airspeed", **{"forward-xyz": "1 0 0"}),
        sensor("Barometer", "barometer"),
        sensor("Magnetometer", "magnetometer"),
        sensor("Distance", "distance-sensor", **{
            "min-distance": 0.5, "max-distance": 100, "draw-debug-points": False,
            "origin": {"xyz": "0 0 0.2", "rpy-deg": "0 -90 0"},
        }),
        sensor("Battery", "battery", **{
            "total-battery-capacity": 36000, "battery-capacity-on-start": 30000,
            "battery-mode": "simple-discharge-mode", "battery-drain-rate-on-start": 1,
        }),
    ]


def sensor_topics(client, match, *, demo):
    return sorted(
        (topic for topic in client.topics.values()
         if topic.topic_type == "published" and "/sensors/" in topic.path
         and (not demo or not topic.path.endswith("/post_process_onnx_image"))
         and match.casefold() in topic.path.casefold()),
        key=lambda topic: (PRIORITY.get(topic.path.rsplit("/", 1)[-1], len(PRIORITY)),
                           topic.path),
    )


def topic_label(path):
    actor, sensor = path.split("/sensors/", 1)
    name = sensor.split("/")[-1]
    label = NAMES.get(name, name.replace("_", " "))
    return f"{actor.rsplit('/', 1)[-1]} / {sensor.split('/')[0]} / {label}"


def image_surface(message, name, depth_range, pygame, np, unpack_image):
    image = unpack_image(message)
    if image.ndim == 2 or image.shape[2] == 1:
        image = image.reshape(message["height"], message["width"])
        if name in ("depth_planar_camera", "depth_camera") and image.dtype.itemsize > 1:
            depth = np.nan_to_num(image.astype(np.float32), nan=depth_range,
                                  posinf=depth_range, neginf=depth_range)
            image = (255 * (1 - np.clip(depth / depth_range, 0, 1))).astype(np.uint8)
        image = np.repeat(image[:, :, None], 3, axis=2)
    else:
        image = image[:, :, :3][:, :, ::-1]  # SDK unpack_image returns OpenCV BGR.
    return pygame.surfarray.make_surface(image.swapaxes(0, 1))


def cloud_points(message, name, np):
    if name == "lidar":
        return np.asarray(message.get("point_cloud", []), dtype=np.float32).reshape(-1, 3)
    values = []
    for reading in message.get(name, []):
        if name == "radar_detections":
            radius = reading["range"] * math.cos(reading["elevation"])
            values.append((radius * math.cos(reading["azimuth"]),
                           radius * math.sin(reading["azimuth"]), reading["velocity"]))
        else:
            point = reading["position_est"]
            values.append((point["x"], point["y"], point["z"]))
    return np.asarray(values, dtype=np.float32).reshape(-1, 3)


def draw_cloud(surface, rect, message, name, distance, font, pygame, np):
    points = cloud_points(message, name, np)
    points = points[np.isfinite(points).all(axis=1)]
    scale = min(rect.width, rect.height) / (2 * distance)
    px = np.rint(rect.width / 2 + points[:, 1] * scale)
    py = np.rint(rect.height / 2 - points[:, 0] * scale)
    inside = (px >= 0) & (px < rect.width) & (py >= 0) & (py < rect.height)
    x, y = px[inside].astype(int), py[inside].astype(int)
    if name == "lidar":
        pixels = pygame.surfarray.pixels3d(surface.subsurface(rect))
        pixels[x, y] = ACCENT
        del pixels
    else:
        for sx, sy in zip(x, y):
            pygame.draw.circle(surface, ACCENT, (rect.x + int(sx), rect.y + int(sy)), 3)
    for fraction in (0.5, 1.0):
        pygame.draw.circle(surface, (52, 71, 89), rect.center, int(scale * distance * fraction), 1)
    pygame.draw.circle(surface, TEXT, rect.center, 3)
    label = f"{len(points):,} returns   |   {distance:g} m   |   forward up"
    surface.blit(font.render(label, True, TEXT, PANEL), (rect.x + 5, rect.y + 4))


def telemetry_rows(message, prefix=""):
    if isinstance(message, Mapping):
        for key, value in message.items():
            yield from telemetry_rows(value, f"{prefix}.{key}" if prefix else str(key))
    elif isinstance(message, (list, tuple)):
        yield prefix, ", ".join(f"{v:.4g}" if isinstance(v, float) else str(v)
                               for v in message[:12]) + (" …" if len(message) > 12 else "")
    else:
        yield prefix, f"{message:.5g}" if isinstance(message, float) else str(message)


def show(topics, latest, lock, args):
    import numpy as np
    import pygame
    from projectairsim.utils import unpack_image

    pygame.display.init()
    pygame.font.init()
    screen = pygame.display.set_mode((1260, 840), pygame.RESIZABLE)
    pygame.display.set_caption("CARLA · Project AirSim Sensors")
    heading = pygame.font.Font(None, 25)
    body = pygame.font.Font(None, 20)
    clock = pygame.time.Clock()
    selected, grid = 0, True
    range_m, depth_m = args.range, args.depth_range
    received = set()
    start = time.monotonic()
    try:
        while args.seconds == 0 or time.monotonic() - start < args.seconds:
            for event in pygame.event.get():
                if event.type == pygame.QUIT:
                    return received
                if event.type != pygame.KEYDOWN:
                    continue
                if event.key in (pygame.K_ESCAPE, pygame.K_q):
                    return received
                if event.key in (pygame.K_LEFT, pygame.K_RIGHT):
                    selected = (selected + (1 if event.key == pygame.K_RIGHT else -1)) % len(topics)
                if event.key in (pygame.K_PAGEUP, pygame.K_PAGEDOWN):
                    selected = (selected + (9 if event.key == pygame.K_PAGEDOWN else -9)) % len(topics)
                if event.key in (pygame.K_TAB, pygame.K_RETURN):
                    grid = not grid
                if event.key in (pygame.K_EQUALS, pygame.K_MINUS):
                    factor = 1.25 if event.key == pygame.K_MINUS else 0.8
                    range_m, depth_m = range_m * factor, depth_m * factor

            with lock:
                frames = latest.copy()
            received.update(frames)
            screen.fill((13, 19, 28))
            status = f"Project AirSim   ·   {len(received)}/{len(topics)} streams received"
            screen.blit(heading.render(status, True, TEXT), (14, 12))
            first = selected // 9 * 9 if grid else selected
            columns = rows = 3 if grid else 1
            width = max(1, (screen.get_width() - 16) // columns)
            height = max(1, (screen.get_height() - 78) // rows)
            for index, topic in enumerate(topics[first:first + columns * rows]):
                x = 8 + index % columns * width
                y = 42 + index // columns * height
                tile = pygame.Rect(x, y, max(1, width - 6), max(1, height - 6))
                pygame.draw.rect(screen, PANEL, tile)
                active = first + index == selected
                if active:
                    pygame.draw.rect(screen, ACCENT, tile, 1)
                screen.set_clip(tile)
                screen.blit(body.render(topic_label(topic.path), True, ACCENT if active else TEXT),
                            (x + 8, y + 7))
                rect = pygame.Rect(x + 4, y + 24, max(1, tile.width - 8), max(1, tile.height - 28))
                frame = frames.get(topic.path)
                if frame is None:
                    screen.blit(body.render("Waiting for data", True, MUTED), (rect.x + 4, rect.y + 5))
                else:
                    name = topic.path.rsplit("/", 1)[-1]
                    try:
                        if topic.message_type == "image" or name in CAMERAS:
                            image = image_surface(frame, name, depth_m, pygame, np, unpack_image)
                            fit = image.get_rect().fit(rect)
                            screen.blit(pygame.transform.smoothscale(image, fit.size), fit)
                            if name in ("depth_planar_camera", "depth_camera"):
                                screen.blit(body.render(f"0–{depth_m:g} m", True, TEXT, PANEL), fit.topleft)
                        elif name in ("lidar", "radar_detections", "radar_tracks"):
                            draw_cloud(screen, rect, frame, name, range_m, body, pygame, np)
                        else:
                            for n, (key, value) in enumerate(telemetry_rows(frame)):
                                if n * 17 + 16 > rect.height:
                                    break
                                screen.blit(body.render(f"{key}   {value}", True, TEXT),
                                            (rect.x + 4, rect.y + 17 * n + 2))
                    except (KeyError, TypeError, ValueError, RuntimeError) as error:
                        screen.blit(body.render(f"Invalid frame · {error}", True, MUTED), rect.topleft)
                screen.set_clip(None)
            help_text = "← / → Select     PgUp / PgDn Page     Tab Grid / Focus     + / − Range     Esc Quit"
            screen.blit(body.render(help_text, True, MUTED), (14, screen.get_height() - 24))
            pygame.display.flip()
            clock.tick(15)
        return received
    finally:
        pygame.quit()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    add_connection_options(parser)
    parser.add_argument("--attach", action="store_true", help="Keep the loaded Project AirSim scene")
    parser.add_argument("--position", nargs=3, type=float, metavar=("X", "Y", "Z"),
                        help="Demo sensor rig location in CARLA metres, with Z up")
    parser.add_argument("--match", default="", help="Show only topics containing this text")
    parser.add_argument("--list", action="store_true", help="List matching topics and exit")
    parser.add_argument("--range", type=positive_float, default=100, help="LiDAR and radar display radius in metres")
    parser.add_argument("--depth-range", type=positive_float, default=100, help="Camera depth display limit in metres")
    parser.add_argument("--seconds", type=float, default=0, help="Close after this many seconds (0 keeps it open)")
    args = parser.parse_args()
    if args.startup_wait < 0 or not math.isfinite(args.startup_wait):
        parser.error("--startup-wait must be finite and nonnegative")
    if args.seconds < 0 or not math.isfinite(args.seconds):
        parser.error("--seconds must be finite and nonnegative")
    if args.position and (args.attach or not all(map(math.isfinite, args.position))):
        parser.error("--position requires three finite coordinates and a demo scene")

    client = make_pas_client(args)
    try:
        client.connect()
        if args.attach:
            client.get_topic_info()
        else:
            position = args.position
            if position is None:
                _, carla_world = connect_carla(args)
                spawns = carla_world.get_map().get_spawn_points()
                if not spawns:
                    parser.error("This map has no spawn points. Supply --position X Y Z.")
                location = spawns[0].location
                position = location.x, location.y, location.z + 12
            x, y, z = position
            if args.startup_wait:
                time.sleep(args.startup_wait)
            load_scene(client, make_scene("SensorViewer", {"SensorDrone": (x, y, -z)},
                                          demo_sensors(), fixed=True))

        topics = sensor_topics(client, args.match, demo=not args.attach)
        if not topics:
            parser.error("No matching Project AirSim sensor streams are published in the scene.")
        if args.list:
            for topic in topics:
                print(topic.path)
            return

        latest = {}
        lock = Lock()

        def receive(topic, message):
            with lock:
                latest[topic.path] = message

        for topic in topics:
            client.subscribe(topic.path, receive)
        received = show(topics, latest, lock, args)
        if args.seconds:
            print(f"Received {len(received)}/{len(topics)} streams.", flush=True)
            for topic in topics:
                if topic.path not in received:
                    print(f"No data: {topic.path}", flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        client.disconnect()


if __name__ == "__main__":
    main()
