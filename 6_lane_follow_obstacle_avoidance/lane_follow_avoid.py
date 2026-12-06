"""Lane following + obstacle avoidance controller for the BMW X5 in worlds/city.wbt.

Pipeline, run once per simulation step:
  1. PERCEPTION (camera)  -> where is the yellow road line?  (angle in radians)
  2. PERCEPTION (LiDAR)   -> is something inside the corridor the car is about to drive through?
  3. PLANNING             -> state machine: FOLLOW_LANE / AVOID / EMERGENCY_STOP / LINE_LOST
  4. CONTROL              -> PID on the line angle + avoidance steering, speed scheduling

Sign conventions (Webots vehicle library):
  steering angle > 0 turns RIGHT, < 0 turns LEFT.
  LiDAR beam 0 is the leftmost beam; beam angles are positive to the LEFT.

Run it (the car's controller field is "<extern>"):
  webots-controller --robot-name=vehicle 6_lane_follow_obstacle_avoidance/lane_follow_avoid.py
Optional environment variables (useful for automated tests):
  SIM_DURATION=60   stop the controller after 60 simulated seconds
  LOG_EVERY=1.0     print a status line every N simulated seconds
"""

import math
import os

import cv2
import numpy as np
from controller import Display
from vehicle import Car

# ----------------------------------------------------------------------------
# Tuning parameters: these are the knobs you will spend most time on.
# ----------------------------------------------------------------------------
CRUISE_SPEED = 30.0        # km/h on a clear road
AVOID_SPEED = 15.0         # km/h while going around an obstacle
LINE_LOST_SPEED = 10.0     # km/h while searching for the line
MAX_STEER = 0.5            # rad, mechanical limit we allow ourselves
MAX_STEER_RATE = 0.04      # rad per control step, smooths the steering wheel

# Lane following (camera)
YELLOW_HSV_LOW = np.array([15, 80, 80])    # OpenCV HSV: H in [0,179]
YELLOW_HSV_HIGH = np.array([35, 255, 255])
ROI_TOP = 0.45             # ignore the top 45 % of the image (sky, buildings)
MIN_LINE_PIXELS = 6        # fewer yellow pixels than this = line not seen
LINE_TARGET = 0.0          # rad. 0 = drive centred on the line.
                           # Negative keeps the line on the LEFT of the car,
                           # i.e. drive in the right-hand lane.
KP, KI, KD = 0.9, 0.01, 2.0
INTEGRAL_LIMIT = 3.0
FILTER_SIZE = 3            # moving average on the measured line angle

# Obstacle avoidance (LiDAR)
CAR_HALF_WIDTH = 1.0       # m (BMW X5 is ~2 m wide)
SAFETY_MARGIN = 0.7        # m added on each side of the corridor
LOOKAHEAD_MIN = 8.0        # m, corridor length at low speed
LOOKAHEAD_PER_KMH = 0.5    # m of extra corridor per km/h
MIN_AHEAD = 1.0            # m, ignore points beside the bumper (not in front of it)
STOP_DISTANCE = 3.5        # m, closer than this inside the corridor -> brake
WHEELBASE = 2.995          # m, BMW X5
K_AVOID = 6.0              # gain of the avoidance steering
CLEAR_TIME = 1.5           # s without obstacle before AVOID -> FOLLOW_LANE
                           # (the LiDAR is on the front bumper: the rest of the
                           # car still has to drive past the obstacle)
LINE_LOST_MAX_STEPS = 400  # steps without line before we give up and stop


class LaneDetector:
    """Camera image -> angle (rad) of the yellow line relative to the heading."""

    def __init__(self, camera):
        self.camera = camera
        self.width = camera.getWidth()
        self.height = camera.getHeight()
        self.fov = camera.getFov()
        self.history = []
        self.mask = np.zeros((self.height, self.width), np.uint8)

    def process(self):
        raw = self.camera.getImage()
        bgra = np.frombuffer(raw, np.uint8).reshape((self.height, self.width, 4))
        hsv = cv2.cvtColor(bgra[:, :, :3], cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, YELLOW_HSV_LOW, YELLOW_HSV_HIGH)
        mask[: int(ROI_TOP * self.height), :] = 0
        self.mask = mask

        rows, cols = np.nonzero(mask)
        if len(cols) < MIN_LINE_PIXELS:
            self.history.clear()
            return None
        # Weight pixels near the bottom of the image more: they are closer to the car.
        weights = (rows - ROI_TOP * self.height + 1.0)
        column = np.average(cols, weights=weights)
        angle = (column / self.width - 0.5) * self.fov

        self.history.append(angle)
        self.history = self.history[-FILTER_SIZE:]
        return float(np.mean(self.history))


class ObstacleDetector:
    """LiDAR scan -> nearest obstacle inside the predicted driving corridor."""

    def __init__(self, lidar):
        self.lidar = lidar
        self.n = lidar.getHorizontalResolution()
        fov = lidar.getFov()
        # beam 0 is on the left (+fov/2), last beam on the right (-fov/2)
        self.angles = fov / 2 - np.arange(self.n) * fov / (self.n - 1)
        self.max_range = lidar.getMaxRange()
        self.points = np.zeros((0, 2))
        self.in_corridor = np.zeros(0, bool)

    def process(self, steering, speed_kmh):
        ranges = np.asarray(self.lidar.getRangeImage(), dtype=float)
        valid = np.isfinite(ranges) & (ranges < self.max_range * 0.99) & (ranges > 0.05)
        x = ranges * np.cos(self.angles)          # forward
        y = ranges * np.sin(self.angles)          # left
        self.points = np.stack([x, y], axis=1)[valid]

        lookahead = LOOKAHEAD_MIN + LOOKAHEAD_PER_KMH * speed_kmh
        # Bend the corridor along the arc the car is currently steering on, so
        # that guard rails on the outside of a bend are not seen as obstacles.
        curvature = math.tan(steering) / WHEELBASE   # > 0 when turning right
        px, py = self.points[:, 0], self.points[:, 1]
        arc_y = -0.5 * curvature * px ** 2           # lateral position of the arc
        lateral = py - arc_y
        half = CAR_HALF_WIDTH + SAFETY_MARGIN
        # px > MIN_AHEAD: objects right beside the bumper are not in our way
        self.in_corridor = (px > MIN_AHEAD) & (px < lookahead) & (np.abs(lateral) < half)

        if not np.any(self.in_corridor):
            return None
        hits_x = px[self.in_corridor]
        hits_lat = lateral[self.in_corridor]
        nearest = float(np.min(hits_x))

        # Which side has more room? Look at everything ahead within the lookahead.
        ahead = (px > 0) & (px < lookahead)
        left_room = np.min(np.where(ahead & (lateral > 0), lateral, 50.0))
        right_room = np.min(np.where(ahead & (lateral < 0), -lateral, 50.0))
        # Which way to swerve: away from the obstacle's centre, unless it sits
        # almost dead ahead, then towards the side with more room.
        centre = float(np.mean(hits_lat))
        if abs(centre) > 0.3:
            go_left = centre < 0
        else:
            go_left = left_room >= right_room
        return {
            "distance": nearest,
            "lateral": centre,
            "go_left": go_left,
            "lookahead": lookahead,
            # how deep into the corridor the obstacle reaches, 0..1
            "urgency": 1.0 - nearest / lookahead,
        }


class PID:
    def __init__(self, kp, ki, kd):
        self.kp, self.ki, self.kd = kp, ki, kd
        self.reset()

    def reset(self):
        self.integral = 0.0
        self.previous = None

    def __call__(self, error):
        if self.previous is None:
            self.previous = error
        if np.sign(error) != np.sign(self.previous):
            self.integral = 0.0  # anti wind-up when we cross the target
        self.integral = float(np.clip(self.integral + error, -INTEGRAL_LIMIT, INTEGRAL_LIMIT))
        derivative = error - self.previous
        self.previous = error
        return self.kp * error + self.ki * self.integral + self.kd * derivative


def draw_debug(display, lane, obstacles, state):
    """Left half: camera mask. Right half: bird's-eye LiDAR view with the corridor."""
    w, h = display.getWidth(), display.getHeight()
    canvas = np.zeros((h, w, 3), np.uint8)
    half = w // 2
    mask = cv2.resize(lane.mask, (half, h), interpolation=cv2.INTER_NEAREST)
    canvas[:, :half][mask > 0] = (255, 255, 0)

    scale = h / 25.0  # 25 m shown vertically
    for (x, y), hit in zip(obstacles.points, obstacles.in_corridor):
        r = int(h - 1 - x * scale)
        c = int(half + half / 2 - y * scale)
        if 0 <= r < h and half <= c < w:
            canvas[r, c] = (255, 0, 0) if hit else (255, 255, 255)
    colour = {"FOLLOW_LANE": (0, 255, 0), "AVOID": (255, 160, 0),
              "EMERGENCY_STOP": (255, 0, 0), "LINE_LOST": (160, 160, 255)}[state]
    canvas[:3, :] = colour
    image = display.imageNew(canvas.tobytes(), Display.RGB, w, h)
    display.imagePaste(image, 0, 0, False)
    display.imageDelete(image)


def main():
    car = Car()  # Car is already a Driver: never create a second robot object.
    timestep = int(car.getBasicTimeStep())

    camera = car.getDevice("camera")
    camera.enable(timestep)
    lidar = car.getDevice("Sick LMS 291")
    lidar.enable(timestep)
    display = car.getDevice("display_th")

    lane = LaneDetector(camera)
    obstacles = ObstacleDetector(lidar)
    pid = PID(KP, KI, KD)

    sim_duration = float(os.environ.get("SIM_DURATION", "0"))
    log_every = float(os.environ.get("LOG_EVERY", "0"))
    gps = car.getDevice("gps")  # only used for logging where the car is
    gps.enable(timestep)
    next_log = 0.0

    state = "FOLLOW_LANE"
    steering = 0.0
    clear_counter = 0
    lost_counter = 0
    min_obstacle_distance = float("inf")
    last_obstacle = None  # remembered while we wait for the corridor to stay clear

    while car.step() != -1:
        t = car.getTime()
        speed = car.getCurrentSpeed()
        if math.isnan(speed):
            speed = 0.0

        # ---------------- perception ----------------
        line_angle = lane.process()
        obstacle = obstacles.process(steering, speed)
        if obstacle:
            last_obstacle = obstacle

        # ---------------- planning ----------------
        if obstacle and obstacle["distance"] < STOP_DISTANCE:
            state = "EMERGENCY_STOP"
            clear_counter = 0
        elif obstacle:
            state = "AVOID"
            clear_counter = 0
        elif state in ("AVOID", "EMERGENCY_STOP"):
            clear_counter += 1
            if clear_counter * timestep / 1000.0 > CLEAR_TIME:
                state = "FOLLOW_LANE"
                pid.reset()
        elif line_angle is None:
            state = "LINE_LOST"
        else:
            state = "FOLLOW_LANE"

        lost_counter = lost_counter + 1 if line_angle is None else 0
        if obstacle:
            min_obstacle_distance = min(min_obstacle_distance, obstacle["distance"])

        # ---------------- control ----------------
        lane_steer = pid(line_angle - LINE_TARGET) if line_angle is not None else steering
        target_speed = CRUISE_SPEED
        brake = 0.0

        if state == "EMERGENCY_STOP":
            target_speed, brake = 0.0, 1.0
            # keep turning away so we can drive off once the corridor is free
            target_steer = -MAX_STEER if last_obstacle["go_left"] else MAX_STEER
        elif state == "AVOID" and obstacle is None:
            # corridor just became clear: drive straight past the obstacle for a moment
            target_steer = 0.0
            target_speed = AVOID_SPEED
        elif state == "AVOID":
            direction = -1.0 if obstacle["go_left"] else 1.0
            avoid_steer = direction * K_AVOID * obstacle["urgency"] / max(obstacle["distance"], 1.0)
            # blend: the closer the obstacle, the less we listen to the lane follower
            w = min(1.0, 0.3 + obstacle["urgency"])
            target_steer = (1 - w) * lane_steer + w * avoid_steer
            target_speed = AVOID_SPEED
        elif state == "LINE_LOST":
            target_steer = steering * 0.98  # hold the last curve, slowly straighten
            target_speed = LINE_LOST_SPEED
            if lost_counter > LINE_LOST_MAX_STEPS:
                target_speed, brake = 0.0, 1.0
        else:
            target_steer = lane_steer
            # slow down in sharp curves
            target_speed = CRUISE_SPEED * (1.0 - 0.5 * min(1.0, abs(target_steer) / MAX_STEER))

        target_steer = float(np.clip(target_steer, -MAX_STEER, MAX_STEER))
        steering += float(np.clip(target_steer - steering, -MAX_STEER_RATE, MAX_STEER_RATE))

        car.setSteeringAngle(steering)
        car.setCruisingSpeed(target_speed)
        car.setBrakeIntensity(brake)

        draw_debug(display, lane, obstacles, state)

        if log_every and t >= next_log:
            next_log += log_every
            x, y, _ = gps.getValues()
            line_txt = "none" if line_angle is None else f"{line_angle:+.2f}"
            obs_txt = "none" if not obstacle else f"{obstacle['distance']:.1f}m"
            print(f"t={t:6.1f}s pos=({x:7.1f},{y:7.1f}) v={speed:5.1f}km/h "
                  f"steer={steering:+.2f} line={line_txt} obstacle={obs_txt} state={state}",
                  flush=True)

        if sim_duration and t >= sim_duration:
            print(f"DONE t={t:.1f}s closest_obstacle_in_corridor={min_obstacle_distance:.2f}m",
                  flush=True)
            break


if __name__ == "__main__":
    main()
