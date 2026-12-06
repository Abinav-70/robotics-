# Module 6 — Lane following + obstacle avoidance (combined controller)

`lane_follow_avoid.py` combines Module 2 (camera lane following) and Module 4
(LiDAR collision avoidance) into a single controller for the BMW X5 in
`worlds/city.wbt`.

```
 camera ──► yellow-line mask ──► line angle ──► PID ───────────┐
                                                                ├─► state machine ─► steering + speed
 LiDAR  ──► points (x fwd, y left) ──► "corridor" check ───────┘
            corridor = car width + margin, bent along the current steering arc
```

States: `FOLLOW_LANE`, `AVOID` (steer around, slow to 15 km/h), `EMERGENCY_STOP`
(obstacle closer than 3.5 m in the corridor), `LINE_LOST` (hold the curve, slow down).

The debug display (`display_th`) shows the camera's yellow mask on the left and a
bird's-eye LiDAR view on the right (red = points inside the corridor). The bar at the top
shows the state: green = follow lane, orange = avoid, red = stop.

## Run it

The car's `controller` field in the world is `<extern>`, so the script runs outside Webots:

1. Install Webots R2025a (https://cyberbotics.com) and the Python packages:
   `pip install numpy opencv-python`
2. Open `worlds/city.wbt` in Webots.
3. From this folder run the Webots launcher, which sets up the Python paths for you:
   - Linux/macOS: `$WEBOTS_HOME/webots-controller --robot-name=vehicle lane_follow_avoid.py`
   - Windows: `"C:\Program Files\Webots\msys64\mingw64\bin\webots-controller.exe" --robot-name=vehicle lane_follow_avoid.py`
4. Press Play in Webots.

Alternative: in the scene tree select `BmwX5 "vehicle"`, change `controller` from
`<extern>` to a controller folder that contains this script (the folder and the
`.py` file must have the same name, e.g. `controllers/lane_follow_avoid/lane_follow_avoid.py`).

## Tuning knobs (top of the file)

| Parameter | Effect |
|---|---|
| `CRUISE_SPEED`, `AVOID_SPEED` | Speeds in km/h |
| `KP`, `KI`, `KD` | PID on the line angle. Raise `KP` if it cuts corners, raise `KD` if it wobbles |
| `LINE_TARGET` | 0 = drive on the yellow line. Negative values keep the line on the left (right-hand lane). Needs re-tuning in sharp bends. |
| `SAFETY_MARGIN`, `LOOKAHEAD_*` | Corridor size: bigger = earlier, wider avoidance but more false alarms from guard rails |
| `K_AVOID` | How hard it swerves |
| `CLEAR_TIME` | How long it keeps going straight after the obstacle leaves the LiDAR's view |
