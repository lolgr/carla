# CARLA Project AirSim Integration

`ACarlaProjectAirSimGameMode` keeps CARLA as the sole Unreal `GameMode` and
starts Project AirSim through its exported `AUnrealSimLoader`. Both therefore
operate in the same Unreal process and `UWorld`; CARLA keeps ownership of the
episode, traffic, maps, and CARLA RPC lifecycle.

The project enables this plugin and uses the integration game mode by default.
To run CARLA without Project AirSim for a session, add `-NoProjectAirSim` to the
editor or server command line.

This is a co-hosting integration. It does not claim that a CARLA actor and a
Project AirSim robot are a single shared vehicle. That requires a dedicated
actor/control/sensor adapter and should remain a separate extension of this
plugin.

## Build

Generate a VS 2026 solution with `blocks_genprojfiles_vs2026.bat`, then build
only `CarlaUnrealEditor` (Development | Win64). A targeted UnrealBuildTool
command is also suitable:

```powershell
& 'C:\CarlaAirsim\UnrealEngine5_carla\Engine\Build\BatchFiles\Build.bat' `
  CarlaUnrealEditor Win64 Development `
  -Project='C:\CarlaAirsim\carla\Unreal\CarlaUnreal\CarlaUnreal.uproject' `
  -2026 -WaitMutex -NoHotReloadFromIDE
```

UnrealBuildTool is incremental: after the first build it recompiles only this
plugin and any out-of-date dependencies.

## Compatibility shim

No CARLA or Project AirSim source file is modified. On the Project AirSim UE
5.8 plugin currently installed here, the stock loader leaves optional Unreal
scene pointers uninitialised. A subsequent `/Sim/LoadScene` can then crash
while it unloads the empty default scene. `FSafeProjectAirSimLoader` lives in
this adapter plugin and initializes only those optional pointers before calling
the stock loader's public API. Keep this shim pinned to the Project AirSim
revision it was built against; remove it when the upstream loader initializes
its own optional pointers.

## Live follow smoke test

Start the project in rendered game mode, then run the test with the Python
interpreter that has Project AirSim's client package:

```powershell
& 'C:\CarlaAirsim\UnrealEngine5_carla\Engine\Binaries\Win64\UnrealEditor.exe' `
  'C:\CarlaAirsim\carla\Unreal\CarlaUnreal\CarlaUnreal.uproject' `
  -game -windowed -ResX=1280 -ResY=720 -quality-level=Low -notrace

& 'C:\Users\Admin\AppData\Local\Python\pythoncore-3.11-64\python.exe' `
  'C:\CarlaAirsim\carla\Unreal\CarlaUnreal\Plugins\CarlaProjectAirSim\Scripts\follow_carla_autopilot.py'
```

The default `--seconds 0` keeps the controller alive until Ctrl+C. After Drone1
loads, the Unreal window switches to a downward view centered on the moving
CARLA car.

The test dynamically loads the local CARLA Python client at
`Saved\CarlaPythonVs2026Build\Release\carla.cp311-win_amd64.pyd`, asks CARLA
Traffic Manager to drive a vehicle, loads Project AirSim `Drone1` once, then
tracks the car's live Unreal actor transform in Project AirSim NED coordinates.
CARLA already serializes Unreal centimetres as metres, so the bridge preserves
X/Y and only changes the sign of Z. Project AirSim's scene is loaded while the
world is paused before the CARLA physics actor is created; the run continuously
checks the car's height against its driving lane so a falling car cannot count
as motion. Drone1 is armed and driven with `move_by_velocity_async`, using car
velocity feed-forward. Override the client locations with `CARLA_PYD` and
`PROJECT_AIRSIM_ROOT` when needed. Results are written to
`Saved\carla_projectairsim_follow_result.json`; an indefinite run also refreshes
`Saved\carla_projectairsim_live_status.json` every two seconds with the source
Unreal position, target, velocity command, road-height error, and tracking error.

## Interactive pygame car and drone follow

`Scripts\pygame_car_drone_follow.py` combines the keyboard-control patterns
from CARLA and Project AirSim in one process. It opens two pygame windows: a
CARLA RGB chase camera and a second camera mounted above and behind the car,
aimed down at its center. The second camera keeps the car framed through turns
and changes in speed.
Its overlay shows the physical Drone1's live tracking error.

```powershell
& 'C:\Users\Admin\AppData\Local\Python\pythoncore-3.11-64\python.exe' `
  'C:\CarlaAirsim\carla\Unreal\CarlaUnreal\Plugins\CarlaProjectAirSim\Scripts\pygame_car_drone_follow.py'
```

Drive the car with `W/S` (throttle/brake), `A/D` (steering), arrow-key
equivalents, `Space` (hand brake), and `R` (reverse). `P` toggles CARLA Traffic
Manager autopilot; `Esc` or `Q` removes the temporary CARLA actors and closes
both windows. Start in autopilot mode with `--autopilot`; use a separate Traffic
Manager port such as `--tm-port 8001` if port 8000 is already in use. The
default 30-second startup wait avoids loading Project AirSim assets during
Unreal's initial asset compilation; use `--startup-wait 0` only after the
editor has already settled.

### Follow with pedestrians

Run `Scripts\pygame_car_drone_follow_with_pedestrians.py` with the same flags
and driving controls. It starts 12 wandering pedestrians near the car's spawn
on maps with a pedestrian navigation mesh. Set `--walkers 20` to change the
count. The demo removes its pedestrians and their controllers on exit.

```powershell
py -3.11 .\Plugins\CarlaProjectAirSim\Scripts\pygame_car_drone_follow_with_pedestrians.py --autopilot
```

## Project AirSim sensor viewer

Start the combined simulator in rendered game mode using the command above.
Use a Python 3.11 environment with the CARLA and Project AirSim clients,
NumPy, and Pygame installed.

```powershell
py -3.11 .\Plugins\CarlaProjectAirSim\Scripts\pygame_projectairsim_sensors.py
```

The viewer loads a stationary sensor drone 12 m above the active map's first
vehicle spawn point. It shows RGB, planar and perspective depth, segmentation,
depth visualization, normalized disparity, surface normals, LiDAR, radar
detections and tracks, distance, IMU, GPS, airspeed, barometer, magnetometer,
battery, and camera calibration messages. Depth is shown in metres. LiDAR and
radar use a top-down view with the sensor's forward direction pointing up.

Use the arrow keys to select a stream, `Page Up` and `Page Down` to switch
pages, `Tab` to toggle the selected stream between grid and full view, `+` and
`-` to adjust the displayed range, and `Esc` to close. Use `--position X Y Z`
to place the demo rig at a specific CARLA world coordinate in metres.

Use `--attach` to browse a Project AirSim scene that is already loaded. The
viewer discovers published sensor topics in that scene, including those on
other robots and static sensor actors. Add `--list` to print topic names or
`--match SurveyLiDAR` to filter the display to matching topics.

## Multi-drone LiDAR survey

```powershell
py -3.11 .\Plugins\CarlaProjectAirSim\Scripts\projectairsim_lidar_sweep.py --plan
py -3.11 .\Plugins\CarlaProjectAirSim\Scripts\projectairsim_lidar_sweep.py --drones 6
```

Six drones fly parallel strips over the active CARLA map by default. The script
uses the map's driving waypoints for the survey rectangle and places the flight
15 m above the highest sampled road or overlapping building bounding box. Use
`--drones`, `--bounds X_MIN X_MAX Y_MIN Y_MAX`, `--altitude`, `--lane-spacing`,
`--speed`, `--range`, and `--points-per-second` to adjust the survey. Coordinates
and distances are in metres. `--plan` shows the route lengths and altitude without loading
a Project AirSim scene. On maps that stream distant geometry, use a survey
rectangle within the loaded area for reliable returns and building bounds.

Each run writes a merged `city_sweep.ply`, a PLY per drone, and `survey.json`
under `Plugins\CarlaProjectAirSim\Saved\LidarSweeps`. Use `--output` to choose
another directory. The clouds share CARLA's world coordinate system in metres
with Z up. The JSON records each drone's route, point count, and completed legs.
Press `Ctrl+C` to finish writing the partial survey and remove the drones.

The demo viewer and survey each replace the current Project AirSim scene in the
active CARLA world. Run them one at a time because the native Project AirSim
topic connection has one consumer. The survey removes its drones on exit.
Both scripts accept `--port` for CARLA RPC and `--topics-port` and
`--services-port` for Project AirSim. Use `--startup-wait 30` if Unreal has just
started or is still compiling assets.
