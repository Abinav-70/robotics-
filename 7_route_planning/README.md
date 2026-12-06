# Module 7 — Route planning, blocked-road recovery and traffic lights

`route_driver.py` drives the BMW X5 in `worlds/city_route.wbt` along a route **you
choose** (a list of points to visit). Module 6 could only follow the yellow line
wherever it went. This one:

1. **Follows a GPS route.** It reads the road network from the `.wbt` file, plans the
   shortest legal route through the intersections (right-hand traffic) and drives it
   with pure-pursuit steering. LiDAR obstacle avoidance from module 6 is still on: the
   car changes lane or overtakes using the other side of the road when it is free.
2. **Recovers from a blocked road.** If every lane is blocked (cones, barrels, a closed
   road), it stops, waits 4 s, marks that lane as closed, does a three-point turn
   (it drives in reverse) and plans a detour.
3. **Obeys traffic lights.** Near an intersection that the map says has lights, a
   second camera looks for lit red, amber and green lamps. The car stops at the stop
   line on red or amber and drives on when the light turns green.

```
 GPS + inertial unit ─► where am I on the route? (distance along, offset across)
 LiDAR ─────────────► obstacle points in route coordinates ─► which lane offset is free?
 traffic-light camera ► red / amber / green (only near a mapped light)
                                   │
 road map (from the .wbt) ─► Dijkstra route ─► state machine ─► speed + pure-pursuit steering
                                   │
            FOLLOW · AVOID · RED_LIGHT · BLOCKED ─► UTURN ─► detour · ARRIVED · STUCK
```

## Files

| File | What it does |
|---|---|
| `route_driver.py` | The controller: localisation, obstacle handling, state machine, steering and speed |
| `road_map.py` | Reads `StraightRoadSegment`, `CurvedRoadSegment` and `RoadIntersection` nodes from the world file, builds the lanes and the turns through each intersection, and plans routes with Dijkstra |
| `traffic_light.py` | Finds lit traffic-light lamps in a camera image (bright, saturated, small, inside a dark housing) |
| `../worlds/city_route.wbt` | `city.wbt` plus an inertial unit, a forward camera `tl_camera` for the lights, and the LiDAR mounted lower (see below) |

## Run it

The car's `controller` field is `<extern>`, so the script runs outside Webots:

1. Install Webots R2025a and the Python packages: `pip install numpy opencv-python`
2. Open `worlds/city_route.wbt` in Webots.
3. From this folder run:
   - Linux/macOS: `$WEBOTS_HOME/webots-controller --robot-name=vehicle route_driver.py`
   - Windows: `"C:\Program Files\Webots\msys64\mingw64\bin\webots-controller.exe" --robot-name=vehicle route_driver.py`
4. Press Play.

### Choose the route

Set `ROUTE` to the points to visit, in world metres (`x,y;x,y;...`). Each point is snapped
to the nearest road and the planner chooses the roads in between. Without `ROUTE` the
car uses `DEFAULT_ROUTE` at the top of `route_driver.py`.

```bash
ROUTE="45,-20;-104,0" $WEBOTS_HOME/webots-controller --robot-name=vehicle route_driver.py
```

On Windows (PowerShell): `$env:ROUTE="45,-20;-104,0"` before the command.

To find coordinates, click a spot on the road in Webots and read its position, or use
the road ends printed by `python road_map.py`.

Other options: `SIM_DURATION=120` stops after 120 simulated seconds, `LOG_EVERY=2`
prints a status line every 2 s, and `SAVE_LIGHT_IMAGES=<folder>` saves every
traffic-light camera frame with its detections.

### What you see

- **Console:** the planned route, then one line for every state change, for example
  `[ 62.9s] FOLLOW -> RED_LIGHT (red light at road intersection)` or
  `[ 13.0s] road(7)->road(8)+ is blocked: planning a detour`.
- **Display `display_th`:** on the left, the traffic-light camera with detected lamps
  circled. On the right, the obstacle points in route coordinates with the chosen lane.
  The coloured bar shows the state.

## Demo

[`../demo/route_blocked_road_light.mp4`](../demo/route_blocked_road_light.mp4) (the blocked-road
scenario, played at 2× speed). The car turns left into road(8), which is closed by cones.
It stops, waits, does a three-point turn, drives the detour and stops at a red light on
the way. The small window in the corner is `display_th`: the traffic-light camera on the
left, and on the right the LiDAR obstacle points along the route with the chosen lane.

To record it yourself (from the repository root, Linux, needs `ffmpeg` for Webots' movie export):

```bash
ROUTE="-48,12" RECORD_FROM=0.5 RECORD_TO=79 MOVIE_SPEED=2 MOVIE_OUT=$PWD/demo/route.mp4 \
  tools/run_sim.sh $PWD/tools/worlds/route_video_s7.wbt $PWD/7_route_planning/route_driver.py 81 /tmp/video.log fastview
```

## Test scenarios

`tools/run_sim.sh` runs Webots headless with `tools/evaluator.py`. The evaluator is a
supervisor that reports how close the car came to every barrel and cone and whether it
hit any of them. Run these from the repository root:

| Scenario | Command | What happens |
|---|---|---|
| Long route, 614 m | `ROUTE="45,-20;-104,0" tools/run_sim.sh $PWD/tools/worlds/route_eval.wbt $PWD/7_route_planning/route_driver.py 150 /tmp/long.log` | Changes lane around the barrels on road(1) and road(2), crosses both lit intersections (stops if red), arrives after about 100 s with 0 hits |
| Traffic light, straight | `ROUTE="45,-10" tools/run_sim.sh $PWD/tools/worlds/route_eval_s4.wbt $PWD/7_route_planning/route_driver.py 35 /tmp/light.log` | Stops at red at 6 s, goes when green at 11 s |
| Traffic light, left turn | `ROUTE="10,-42" tools/run_sim.sh $PWD/tools/worlds/route_eval_s4.wbt $PWD/7_route_planning/route_driver.py 50 /tmp/left.log` | Waits for the green left-turn arrow (about 35 s) |
| Blocked road | `ROUTE="-48,12" tools/run_sim.sh $PWD/tools/worlds/route_eval_s7.wbt $PWD/7_route_planning/route_driver.py 120 /tmp/blocked.log` | Turns left into road(8), which is closed by cones → stops 6 m before them → after 4 s, U-turn → 280 m detour (with a red light on the way) → arrives at 77 s, 0 hits |

## How it works

### Road map and route (`road_map.py`)
- Every road segment gives two **lanes**, one per direction (`road(7)+` is in the drawing
  direction, `road(7)-` is the opposite one). Each lane is a list of points every 0.5 m
  on the road centre line. The car drives at an offset of half a lane width
  (−2.69 m) to the right of it.
- Road ends that touch an intersection's arm are joined with **turn connectors** (smooth
  Bézier curves): straight, left or right. U-turns inside intersections are not allowed.
  Roads are connected by geometry, not by the `startJunction`/`endJunction` labels,
  because some of those labels in the world are wrong.
- **Dijkstra** finds the shortest route from the car's lane to each goal in turn. Closed
  lanes are skipped.
- The route remembers where it enters each intersection, which turn it takes there and
  whether that approach has a traffic light.

### Obstacles (`route_driver.py`)
- In `city.wbt` the LiDAR sits on top of the bumper, about 0.85 m above the road. Traffic
  cones are only 0.47 m tall, so it looked straight over them. In `city_route.wbt` it is
  mounted about 0.3 m above the road and scans every 0.5° instead of every 1°, so a
  thin cone gets at least two beams.
- A scan plane that low reaches the road when the car pitches forward under braking:
  0.8° of pitch puts the road surface about 24 m ahead. That shows up as a fake wall
  across the lane. The roads are flat, so the inertial unit's pitch and roll tell us
  where each beam meets the road (`LIDAR_HEIGHT / tilt`), and returns at or beyond that
  distance are dropped.
- LiDAR points are turned into world coordinates and kept for 4 s in a 30 cm grid, so
  the car still knows about a barrel after it has passed out of the LiDAR's view and is
  beside the car. A cell counts only after 3 hits, and a lone beam with no neighbour at a
  similar distance is ignored. Both filters remove stray returns.
- Points are expressed as (distance along the route, offset across it). For each
  candidate offset (own lane, own outer lane, and outside intersections the two lanes of
  the other side), the car checks two things: is the strip ahead free, and is the strip
  it would sweep through while moving over free? The sweep check uses the lane-change
  rate, so it knows where the car will be when it reaches each point.
- No free offset → slow down and stop 6 m before the obstacle (`BLOCKED`).

### Blocked-road recovery
- After `BLOCK_WAIT` (4 s) in `BLOCKED`, that lane (one direction of the road) is added to
  the closed list. Inside an intersection the obstacle is usually in the mouth of the road
  we turn into, so that road is closed instead. The other direction stays open, so a goal
  on a half-closed road can still be reached from the other side.
- The route is replanned from the car's position facing the other way. The car does a
  three-point turn: forward with full left lock until it nears the road edge or an
  obstacle, back with full right lock, and repeat until it faces the new route.

### Traffic lights (`traffic_light.py`)
- The camera is only switched on within 45 m of an approach that the map says has a
  light. Images are read 10 times per second.
- A lit lamp is a small, very bright and saturated blob of red, amber or green inside a
  dark ring (the lamp housing). The ring check rejects red stripes on buildings and signs.
- The big crossroads has a straight-on light head and a **left-turn arrow head** on the
  same arm. The arrow is red while straight-on traffic has green, so the detector reads
  only the head for our manoeuvre: the rightmost lit lamp when going straight or turning
  right, the leftmost one (the arrow) when turning left.
- A state must be seen in 3 of the last 6 frames before it counts. On amber the car still
  goes if it is too close to stop comfortably. Once the bumper reaches the stop line on
  green, the car is committed to crossing.
- Safety net: if a light stays red for more than 45 s (longer than the 42 s light cycle),
  it is treated as broken and the car proceeds like at a stop sign.

## Tuning knobs (top of `route_driver.py`)

| Parameter | Effect |
|---|---|
| `CRUISE_SPEED`, `LANE_CHANGE_SPEED`, `LIGHT_APPROACH_SPEED` | Speeds in km/h |
| `A_LAT`, `A_BRAKE` | Comfort limits: sideways acceleration in curves, braking |
| `MARGIN` | Free space wanted on each side of the car when passing an obstacle |
| `LOOKAHEAD` | How far ahead obstacles are checked |
| `OFFSET_RATE` | How quickly the car moves sideways (m per m driven) |
| `STOP_GAP` | Distance kept from an obstacle we cannot pass |
| `BLOCK_WAIT` | How long to wait before giving up on a blocked road |
| `LIGHT_RANGE`, `RED_TIMEOUT` | Where light detection starts; when a red light counts as broken |

## Limitations

- The map is read from the world file, so `WORLD_FILE` must match the world you open.
- The traffic-light detector is tuned for the Webots light models in this world. Lights
  that are not in the map (for example ones you add yourself) are ignored.
- There are no other moving cars. A parked car in our lane is just an obstacle, and the
  car overtakes it using the other side of the road when that is free.
