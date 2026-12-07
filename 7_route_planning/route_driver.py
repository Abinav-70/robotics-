"""Route following + obstacle avoidance + blocked-road recovery + traffic lights.

The BMW X5 in worlds/city_route.wbt drives a route you choose (a list of
points to visit) instead of just following the yellow line.

Every 10 ms control step:

  LOCALISATION  GPS (position) + inertial unit (heading) -> where on the route are we?
  PERCEPTION    LiDAR -> obstacle points in route coordinates (distance along, offset across)
                traffic-light camera -> red / amber / green, only near a mapped light
  PLANNING      lateral: which lane offset is free?  (own lane, overtake, ... or BLOCKED)
                speed:   cruise, curves, red lights, obstacles, the goal
                recovery: road blocked for a while -> U-turn + plan a detour
  CONTROL       pure pursuit steering on the offset route, cruise-control speed

Run it (the car's controller field is "<extern>"):
  webots-controller --robot-name=vehicle route_driver.py

Two ways to tell the car where to go:
  keyboard (default)   click the 3D view in Webots, then while the car drives:
                         Left / Right / Up arrow   turn left / right / go straight at the next intersection
                         Down arrow                turn around here (three-point turn)
                         Space                     stop / drive on
  ROUTE="45,-20;-60,-105"   drive to these points in order (world metres, x,y;x,y;...);
                            the planner picks the turns
Other optional environment variables:
  SIM_DURATION=120          stop the controller after 120 simulated seconds
  LOG_EVERY=2               print a status line every 2 simulated seconds
  SAVE_LIGHT_IMAGES=dir     save every traffic-light camera frame (with detections) there
"""

import math
import os

import cv2
import numpy as np
from controller import Display, Keyboard
from vehicle import Car

import traffic_light
from road_map import RoadMap, wrap

HERE = os.path.dirname(os.path.abspath(__file__))
WORLD_FILE = os.path.join(HERE, "..", "worlds", "city_route.wbt")

# Keyboard driving: a turn chosen closer than this to the intersection (or while
# already in it) is used for the intersection after it.
TURN_COMMIT_DIST = 4.0       # m before the stop line
TURN_COMMIT_TIME = 1.0       # s of driving before the stop line
SLOW_TURN_CHANGE = 2.0       # m/s; slower than this (e.g. stopped at a light) the turn can still change

# Speeds (km/h)
CRUISE_SPEED = 30.0
LANE_CHANGE_SPEED = 18.0
LIGHT_APPROACH_SPEED = 22.0
A_LAT = 2.0                  # m/s^2 allowed sideways acceleration in curves
A_BRAKE = 2.5                # m/s^2 comfortable braking

# Car geometry (BMW X5 PROTO; the GPS sits on the rear axle)
WHEELBASE = 2.995
FRONT = 3.9                  # rear axle -> front bumper
REAR = 1.0                   # rear axle -> rear bumper
HALF_WIDTH = 1.0
LIDAR_X = 3.91               # LiDAR position ahead of the rear axle
LIDAR_HEIGHT = 0.32          # m, scan plane above the road surface (measured 0.32-0.36 in city_route.wbt)
GROUND_KEEP = 0.8            # keep returns closer than 80 % of the distance where a beam meets the road
MAX_STEER = 0.6              # rad (the PROTO allows 1.0)

# Obstacles
MARGIN = 0.6                 # m of free space wanted on each side of the car
LOOKAHEAD = 30.0             # m checked ahead of the bumper
MIN_HITS = 3                 # LiDAR frames a grid cell must be seen in to count
MEMORY_TIME = 4.0            # s, remember LiDAR points (to drive past what is now beside us)
STOP_GAP = 6.0               # m left between bumper and an obstacle we cannot pass
OFFSET_RATE = 0.16           # m of sideways shift per metre driven (smooth lane change)
OFFSET_HOLD = 2.0            # s to keep a chosen lane offset while it stays free (no flip-flop)

# Blocked road recovery
BLOCK_WAIT = 4.0             # s to wait in front of a blocked road before giving up on it

# Traffic lights
LIGHT_RANGE = 45.0           # m before the stop line where we start looking
LIGHT_CAMERA_PERIOD = 100    # ms between traffic-light images (10 per second)
RED_TIMEOUT = 45.0           # s; longer than a full light cycle (42 s) = the light is broken
STOP_LINE_GAP = 1.0          # m before the intersection where the bumper stops


class RouteDriver:
    def __init__(self):
        self.car = Car()
        self.dt_ms = int(self.car.getBasicTimeStep())
        self.dt = self.dt_ms / 1000.0
        dev = self.car.getDevice
        self.gps = dev("gps")
        self.imu = dev("inertial unit")
        self.lidar = dev("Sick LMS 291")
        self.tl_cam = dev("tl_camera")
        for d in (self.gps, self.imu, self.lidar):
            d.enable(self.dt_ms)
        self.camera_on = False          # the traffic-light camera is switched on only near lights
        self.display = dev("display_th")

        n = self.lidar.getHorizontalResolution()
        fov = self.lidar.getFov()
        self.beam_angles = fov / 2 - np.arange(n) * fov / (n - 1)  # left -> right
        self.lidar_max = self.lidar.getMaxRange()

        self.map = RoadMap(WORLD_FILE)
        self.goals = parse_route(os.environ.get("ROUTE"))
        self.keys_mode = not self.goals             # no ROUTE given: you steer with the keyboard
        self.keyboard = self.car.getKeyboard()
        self.keyboard.enable(self.dt_ms)
        self.keys_down = set()
        self.key_script = parse_key_script(os.environ.get("KEY_SCRIPT"))   # automated tests only
        self.next_turn = "straight"     # keyboard mode: turn to take at the next intersection
        self.turn_for_upcoming = True   # False: next_turn is for the intersection after the one we are in
        self.paused = False
        self.prev_lane = None
        self.save_light_dir = os.environ.get("SAVE_LIGHT_IMAGES")
        if self.save_light_dir:
            os.makedirs(self.save_light_dir, exist_ok=True)
        self.path = None
        self.idx = None                 # index of our position on the path
        self.blocked_segments = set()

        self.state = "FOLLOW"
        self.state_since = 0.0
        self.offset = None              # current sideways offset from the road centre (+ = left)
        self.target_offset = None
        self.memory = {}                # grid cell -> (time, x, y, times seen): recent LiDAR points
        self.steering = 0.0
        self.light = None               # debounced traffic light state
        self.target_since = 0.0         # when target_offset last changed
        self.light_turn = "straight"     # manoeuvre at the next light (picks the head to read)
        self.light_filter = traffic_light.LightFilter()
        self.light_key = None           # which approach self.light belongs to
        self.lamps = []
        self.red_since = None
        self.passed_entries = set()
        self.uturn = None
        self.log_next = 0.0
        self.events = []
        self.steps = 0

    # ------------------------------------------------------------------
    # helpers
    # ------------------------------------------------------------------
    def pose(self):
        x, y, _ = self.gps.getValues()
        yaw = self.imu.getRollPitchYaw()[2]
        return x, y, yaw

    def speed(self):
        v = self.car.getCurrentSpeed()
        return 0.0 if math.isnan(v) else v / 3.6     # m/s

    def set_state(self, state, why=""):
        if state != self.state:
            self.event(f"{self.state} -> {state}" + (f" ({why})" if why else ""))
            self.state = state
            self.state_since = self.car.getTime()

    def event(self, text):
        line = f"[{self.car.getTime():6.1f}s] {text}"
        self.events.append(line)
        print(line, flush=True)

    def plan(self, x, y, yaw):
        if self.keys_mode:
            path = self.plan_keys(x, y, yaw)
        else:
            path = self.plan_goals(x, y, yaw)
        if path is None:
            return None
        self.use_path(path)
        if not self.keys_mode:
            self.event(f"route ({path.length:.0f} m): {path.describe()}")
        return path

    def use_path(self, path):
        self.path, self.idx = path, 0          # every new path starts where the car is
        self.lane_offset = -path.lane_width / 2          # inner lane on the right
        if self.offset is None:
            self.offset = self.target_offset = self.lane_offset

    def plan_goals(self, x, y, yaw):
        remaining = self.remaining_goals()
        try:
            path = self.map.plan_route((x, y, yaw), remaining, self.blocked_segments)
        except ValueError as err:
            self.event(f"planning failed: {err}")
            return None
        if path is None:
            self.event("no route to the goal avoids the blocked roads")
        return path

    def plan_keys(self, x, y, yaw, lane=None, committed=None):
        """Keyboard mode: drive on from here, taking next_turn at the coming intersection.

        lane: the lane we are on (default: find it from the pose). committed: the turn
        already fixed for the intersection right ahead (too close to change it).
        """
        try:
            if lane is None:
                lane, idx = self.map.locate(x, y, yaw)
            else:
                idx = self.map.nearest_index(lane, x, y)
        except ValueError as err:
            self.event(f"planning failed: {err}")
            return None
        turns = ([committed] if committed else []) + [self.next_turn, "straight"]
        path, taken = self.map.plan_turns(lane, idx, turns, self.blocked_segments)
        k = 1 if committed else 0
        if len(taken) > k and taken[k] != self.next_turn and len(path.intersection_entries) > k:
            entry = path.intersection_entries[k]
            self.event(f"cannot turn {self.next_turn} at {entry['intersection']}: "
                       f"{self.turn_problem(entry['incoming'], self.next_turn)}; going {taken[k]}")
        return path

    def turn_problem(self, incoming, turn):
        """Why `turn` cannot be taken from lane `incoming` (for the console)."""
        options = [n for n in self.map.next[incoming]
                   if self.map.lanes[n].is_connector and self.map.lanes[n].turn == turn]
        if not options:
            return f"there is no {turn} turn there"
        where = "straight ahead" if turn == "straight" else f"to the {turn}"
        return f"the road {where} was found closed earlier"

    def replan_keys(self, x, y, s_front, v):
        """Re-plan after a key press or when we left an intersection."""
        lane = self.path.lane_ids[self.idx]
        committed = None
        if not self.map.lanes[lane].is_connector:
            entry = self.upcoming_entry(s_front)
            # moving: too late to swing into another turn in the last metres. Stopped or
            # crawling (e.g. waiting at a red light) the car can still take any turn.
            limit = max(TURN_COMMIT_DIST, v * TURN_COMMIT_TIME) if v > SLOW_TURN_CHANGE else 0.0
            if entry is not None and entry["s"] - s_front < limit:
                committed = entry["turn"]
        path = self.plan_keys(x, y, 0.0, lane=lane, committed=committed)
        if path is not None:
            self.use_path(path)
        return committed

    def upcoming_entry(self, s_front):
        ahead = [e for e in self.path.intersection_entries if e["s"] > s_front - 1.0]
        return ahead[0] if ahead else None

    # ------------------------------------------------------------------
    # keyboard
    # ------------------------------------------------------------------
    def read_keys(self, t):
        """Keys pressed since the last step (each press counts once)."""
        now = set()
        k = self.keyboard.getKey()
        while k != -1:
            now.add(k & Keyboard.KEY)
            k = self.keyboard.getKey()
        pressed = now - self.keys_down
        self.keys_down = now
        names = {Keyboard.LEFT: "left", Keyboard.RIGHT: "right", Keyboard.UP: "straight",
                 Keyboard.DOWN: "turn around", ord(" "): "space"}
        out = [names[k] for k in pressed if k in names]
        while self.key_script and self.key_script[0][0] <= t:
            out.append(self.key_script.pop(0)[1])
        return out

    def handle_keys(self, keys, x, y, yaw, s_front, v):
        for key in keys:
            if key == "space":
                self.paused = not self.paused
                self.event("stopped (space)" if self.paused else "driving on (space)")
            elif key == "turn around":
                if self.state in ("UTURN", "STUCK") or self.map.lanes[self.path.lane_ids[self.idx]].is_connector:
                    self.event("cannot turn around here")
                    continue
                path = self.plan_keys(x, y, wrap(yaw + math.pi))
                if path is not None:
                    self.start_uturn(path, x, y, "you asked to turn around")
            elif key == self.next_turn and self.turn_for_upcoming:
                # already chosen: nothing to re-plan, but confirm it so the key is not ignored silently
                entries = [e for e in self.path.intersection_entries if e["s"] > s_front - 1.0]
                if entries:
                    self.event(f"next turn: {key.upper()} at {entries[0]['intersection']}, "
                               f"{entries[0]['s'] - s_front:.0f} m ahead")
                else:
                    self.event(f"next turn: {key.upper()} at the next intersection")
            else:
                self.next_turn = key
                committed = self.replan_keys(x, y, s_front, v)
                self.turn_for_upcoming = committed is None
                s_front = self.path.project(x, y)[1] + FRONT         # distances on the new path
                entries = [e for e in self.path.intersection_entries if e["s"] > s_front - 1.0]
                k = 0 if committed is None else 1
                if committed is not None and entries:
                    self.event(f"too close to {entries[0]['intersection']} to change the turn: "
                               f"going {committed} there")
                if len(entries) > k and entries[k]["turn"] == key:
                    self.event(f"next turn: {key.upper()} at {entries[k]['intersection']}, "
                               f"{entries[k]['s'] - s_front:.0f} m ahead")
                elif len(entries) <= k:
                    self.event(f"next turn: {key.upper()} at the next intersection")

    def lane_changed(self, lane, x, y, s_front, v):
        """Track entering/leaving intersections. Returns True if we re-planned."""
        prev, self.prev_lane = self.prev_lane, lane
        if prev is None or lane == prev:
            return False
        now_in = self.map.lanes[lane].is_connector
        was_in = self.map.lanes[prev].is_connector
        if now_in and not was_in:                          # driving into an intersection
            if self.keys_mode:
                turn, name = self.map.lanes[lane].turn, self.map.lanes[lane].intersection
                if self.turn_for_upcoming:
                    self.next_turn = "straight"            # the chosen turn is used up
                self.turn_for_upcoming = True
                self.event(f"turning {turn} at {name}; next turn: {self.next_turn.upper()}"
                           f" (arrow keys to change)")
        elif was_in and not now_in:                        # out of the intersection
            self.passed_entries.clear()
            if self.keys_mode:
                self.replan_keys(x, y, s_front, v)         # extend the path past the next intersection
                return True
        return False

    def start_uturn(self, new_path, x, y, why):
        new_path.lane_offset = -new_path.lane_width / 2
        self.uturn = {"phase": "forward", "start": (x, y), "frame": self.path, "new_path": new_path,
                      "target_yaw": float(new_path.headings[min(20, len(new_path.headings) - 1)])}
        self.passed_entries = set()
        self.set_state("UTURN", f"three-point turn: {why}")

    def remaining_goals(self):
        if self.path is None:
            return list(self.goals)
        s = self.path.s[self.idx] if self.idx is not None else 0.0
        done = sum(1 for gs in self.path.goal_s if gs <= s + 2.0)
        return list(self.path.goals[done:])

    # ------------------------------------------------------------------
    # perception
    # ------------------------------------------------------------------
    def obstacle_points(self, x, y, yaw, t):
        """LiDAR -> world points, kept for MEMORY_TIME, returned in route coordinates."""
        r = np.asarray(self.lidar.getRangeImage(), dtype=float)
        ok = np.isfinite(r) & (r > 0.1) & (r < self.lidar_max * 0.99)
        # a lone beam with no neighbour at a similar distance is a stray return:
        # keep a point only if the beam next to it also hit something close by
        rr = np.where(ok, r, 1e6)
        left_n = np.abs(rr - np.roll(rr, 1)) < 0.5 + 0.05 * rr
        right_n = np.abs(rr - np.roll(rr, -1)) < 0.5 + 0.05 * rr
        left_n[0] = right_n[-1] = False
        ok &= left_n | right_n
        # the scan plane sits low (to see cones), so when the car pitches forward
        # under braking it reaches the road a few tens of metres ahead. The roads are
        # flat: with the inertial unit's pitch/roll we know where each beam meets the
        # road, and anything at or beyond that distance is road surface.
        roll, pitch = self.imu.getRollPitchYaw()[:2]
        down = pitch * np.cos(self.beam_angles) - roll * np.sin(self.beam_angles)   # beam tilt
        ground = np.where(down > 1e-4, LIDAR_HEIGHT / np.maximum(down, 1e-4), np.inf)
        ok &= r < GROUND_KEEP * ground
        lx = LIDAR_X + r[ok] * np.cos(self.beam_angles[ok])
        ly = r[ok] * np.sin(self.beam_angles[ok])
        # the side beams graze our own front corners: drop points on the car itself
        not_self = (lx > FRONT + 0.6) | (np.abs(ly) > HALF_WIDTH + 0.6)
        lx, ly = lx[not_self], ly[not_self]
        c, s = math.cos(yaw), math.sin(yaw)
        wx, wy = x + c * lx - s * ly, y + s * lx + c * ly
        near = np.hypot(lx, ly) < LOOKAHEAD + 15.0
        for px, py in zip(wx[near], wy[near]):
            key = (round(px / 0.3), round(py / 0.3))                     # 30 cm grid
            seen = self.memory.get(key, (0, 0, 0, 0))[3]
            self.memory[key] = (t, px, py, seen + 1)
        self.memory = {k: v for k, v in self.memory.items() if v[0] > t - MEMORY_TIME}
        # a real object is seen frame after frame; a single stray return is ignored
        pts = np.array([(px, py) for _, px, py, n in self.memory.values() if n >= MIN_HITS])
        if len(pts) == 0:
            return np.zeros((0, 2))
        return self.to_route_frame(pts)

    def to_route_frame(self, pts):
        """World points -> (s along route, lateral offset +left) for points near our stretch."""
        p = self.path
        lo = max(0, self.idx - 30)
        hi = min(len(p.points), self.idx + int((LOOKAHEAD + 15) / 0.5))
        seg = p.points[lo:hi]
        d2 = ((pts[:, None, :] - seg[None, :, :]) ** 2).sum(axis=2)
        j = np.argmin(d2, axis=1)
        h = p.headings[lo + j]
        rel = pts - seg[j]
        along = p.s[lo + j] + np.cos(h) * rel[:, 0] + np.sin(h) * rel[:, 1]
        lateral = -np.sin(h) * rel[:, 0] + np.cos(h) * rel[:, 1]
        # keep only points on the road surface (not guard rails, kerbs, buildings)
        on_road = np.abs(lateral) < p.half_width - 0.4
        # ignore points that matched the end of the window (they belong elsewhere)
        inside = (j > 0) & (j < len(seg) - 1)
        return np.stack([along, lateral], axis=1)[on_road & inside]

    def camera(self, on):
        if on and not self.camera_on:
            self.tl_cam.enable(LIGHT_CAMERA_PERIOD)
        elif not on and self.camera_on:
            self.tl_cam.disable()
            self.lamps = []
        self.camera_on = on

    def read_traffic_light(self):
        self.camera(True)
        if self.steps % (LIGHT_CAMERA_PERIOD // self.dt_ms):
            return self.light                 # no new image yet
        img = np.frombuffer(self.tl_cam.getImage(), np.uint8).reshape(
            self.tl_cam.getHeight(), self.tl_cam.getWidth(), 4)[:, :, :3]
        state, self.lamps = traffic_light.detect(img, self.light_turn)
        if self.save_light_dir:                    # debugging aid: SAVE_LIGHT_IMAGES=<folder>
            out = img.copy()
            for colour, lx, ly, _ in self.lamps:
                cv2.circle(out, (int(lx), int(ly)), 6, (255, 255, 255), 1)
            cv2.imwrite(os.path.join(self.save_light_dir, f"light_{self.car.getTime():07.1f}_{state}.png"), out)
        return self.light_filter.update(state)

    # ------------------------------------------------------------------
    # planning
    # ------------------------------------------------------------------
    def band_blocked(self, obs, s_from, s_to, offset_a, offset_b=None):
        """Is any obstacle point in the strip between offsets a..b (car width + margin)?"""
        if offset_b is None:
            offset_b = offset_a
        lo, hi = min(offset_a, offset_b) - HALF_WIDTH - MARGIN, max(offset_a, offset_b) + HALF_WIDTH + MARGIN
        m = (obs[:, 0] > s_from) & (obs[:, 0] < s_to) & (obs[:, 1] > lo) & (obs[:, 1] < hi)
        return obs[m]

    def sweep_blocked(self, obs, s_front, off):
        """Obstacle points the car would hit while shifting from self.offset to off.

        The shift is proportional to the distance driven (OFFSET_RATE), so for a
        point d metres ahead of the bumper we know where the car will be when its
        front reaches it (d) and when its rear has passed it (d + car length).
        Points already beside the car only need to clear the body itself.
        """
        cur, delta = self.offset, off - self.offset
        if abs(delta) < 0.05 or len(obs) == 0:
            return obs[:0]
        ds = obs[:, 0] - s_front
        span = abs(delta) / OFFSET_RATE                # metres needed for the shift

        def at(d):                                     # car offset when the front has driven d
            return cur + np.sign(delta) * np.minimum(abs(delta), OFFSET_RATE * np.maximum(d, 0.0))

        o1, o2 = at(ds), at(ds + FRONT + REAR)
        lo, hi = np.minimum(o1, o2), np.maximum(o1, o2)
        margin = np.where(ds > 0, MARGIN, 0.2)
        m = ((ds > -(FRONT + REAR)) & (ds < span + 1.0) &
             (obs[:, 1] > lo - HALF_WIDTH - margin) & (obs[:, 1] < hi + HALF_WIDTH + margin))
        return obs[m]

    def choose_offset(self, obs, s_car):
        """Pick a lateral offset whose strip ahead is free. None = everything blocked."""
        lw = self.path.lane_width
        s_front = s_car + FRONT
        in_junction = self.path.road_map.lanes[self.path.lane_ids[self.idx]].is_connector
        # (offset, cost): own inner lane; a small nudge of 1-2 m within our side of the
        # road (enough for a cone, and quick: about 10 m of driving); own outer lane;
        # then the other side of the road
        own = -lw / 2
        candidates = [(own, 0.0), (own - 1.0, 0.3), (own + 1.0, 0.4), (own - 2.0, 0.6),
                      (-1.5 * lw, 1.0)]
        if not in_junction:
            candidates += [(lw / 2, 4.0), (1.5 * lw, 5.0)]
        best = None
        for off, cost in candidates:
            if abs(off) + HALF_WIDTH > self.path.half_width - 0.3:
                continue
            # the strip we would sweep while moving across, then the target strip itself
            if len(self.sweep_blocked(obs, s_front, off)):
                continue
            if len(self.band_blocked(obs, s_car - REAR - 1.0, s_front + LOOKAHEAD, off)):
                continue
            if abs(off - self.target_offset) < 0.05 and self.car.getTime() - self.target_since < OFFSET_HOLD:
                return off                                 # just chosen and still free: keep it
            cost += 0.15 * abs(off - self.target_offset)   # small penalty: don't flip-flop
            if best is None or cost < best[0]:
                best = (cost, off)
        return None if best is None else best[1]

    def light_stop(self, s_front, v):
        """Distance-to-stop if a traffic light ahead says stop, else None."""
        upcoming = [e for e in self.path.intersection_entries
                    if e["has_light"] and e["s"] > s_front - 1.0
                    and (e["intersection"], e["incoming"]) not in self.passed_entries]
        if not upcoming:
            self.light = None
            self.camera(False)
            return None, None
        entry = upcoming[0]
        dist = entry["s"] - STOP_LINE_GAP - s_front
        if dist > LIGHT_RANGE:
            self.light_filter.reset()
            self.light = None
            self.camera(False)
            return None, entry
        self.light_turn = entry["turn"]
        seen = self.read_traffic_light()
        key = (entry["intersection"], entry["incoming"])
        if seen is None and self.light in ("red", "amber") and self.light_key == key:
            seen = self.light          # lamp out of view (e.g. a roadside light right beside us): stay stopped
        self.light, self.light_key = seen, key
        now = self.car.getTime()
        if dist < 0.3 and self.light in (None, "green"):
            self.passed_entries.add((entry["intersection"], entry["incoming"]))   # in it: commit
            return None, entry
        if self.light in ("red", "amber"):
            if self.light == "amber" and dist < v * v / (2 * 4.0):
                return None, entry                    # too close to stop safely: go on amber
            if self.red_since is None:
                self.red_since = now
            if now - self.red_since > RED_TIMEOUT:
                if dist < 0.5:
                    self.event(f"light stuck on red for {RED_TIMEOUT} s: treating it as a stop sign")
                    self.passed_entries.add((entry["intersection"], entry["incoming"]))
                return None, entry
            return dist, entry
        self.red_since = None
        return None, entry

    # ------------------------------------------------------------------
    # U-turn (three-point turn) used by blocked-road recovery
    # ------------------------------------------------------------------
    def uturn_step(self, x, y, yaw, obs_front_min):
        u = self.uturn
        target = u["target_yaw"]
        err = abs(wrap(target - yaw))
        if err < math.radians(20):
            return "done"
        heading = np.array([math.cos(yaw), math.sin(yaw)])
        front = np.array([x, y]) + FRONT * heading
        rear = np.array([x, y]) - REAR * heading
        lat_front = abs(u["frame"].project(*front)[2])
        lat_rear = abs(u["frame"].project(*rear)[2])
        edge = u["frame"].half_width - 1.3
        if u["phase"] == "forward":
            if obs_front_min < 2.0 or lat_front > edge:
                u["phase"], u["start"] = "reverse", (x, y)
            return -MAX_STEER, 5.0                    # full left, slowly forward
        moved = math.hypot(x - u["start"][0], y - u["start"][1])
        if lat_rear > edge or moved > 4.0:
            u["phase"] = "forward"
        return MAX_STEER, -5.0                        # full right, slowly backwards

    # ------------------------------------------------------------------
    def step(self):
        t = self.car.getTime()
        x, y, yaw = self.pose()
        v = self.speed()
        if self.path is None and self.state != "STUCK":
            if self.plan(x, y, yaw) is None:
                self.set_state("STUCK", "no route")
        if self.state in ("STUCK", "ARRIVED"):
            self.drive(0.0, 0.0, brake=1.0)
            return

        p = self.path
        self.idx, s_car, lateral = p.project(x, y, self.idx)
        s_front = s_car + FRONT
        obs = self.obstacle_points(x, y, yaw, t)

        # ---------------- keyboard + intersection bookkeeping ----------------
        if self.state != "UTURN":
            if self.keys_mode:
                keys = self.read_keys(t)
                if keys:
                    self.handle_keys(keys, x, y, yaw, s_front, v)
                    if self.state == "UTURN":
                        return
            if self.path is not p:                       # re-planned: find ourselves on the new path
                p = self.path
                self.idx, s_car, lateral = p.project(x, y, self.idx)
                s_front = s_car + FRONT
            if self.lane_changed(p.lane_ids[self.idx], x, y, s_front, v):
                p = self.path
                self.idx, s_car, lateral = p.project(x, y, self.idx)
                s_front = s_car + FRONT

        # ---------------- U-turn manoeuvre ----------------
        if self.state == "UTURN":
            front_pts = self.lidar_front_min()
            result = self.uturn_step(x, y, yaw, front_pts)
            if result == "done":
                self.memory.clear()
                self.set_state("FOLLOW", "U-turn complete")
                self.use_path(self.uturn["new_path"])
                self.idx, _, lateral = self.path.project(x, y, 0)
                self.offset, self.target_offset = lateral, self.lane_offset   # glide back into lane
                self.prev_lane = self.path.lane_ids[self.idx]
                return
            steer, kmh = result
            self.drive(steer, kmh)
            return

        # ---------------- lateral planning ----------------
        speed_limits = [CRUISE_SPEED / 3.6]
        free_offset = self.choose_offset(obs, s_car)
        blocked_at = stop_dist = None
        if free_offset is None:
            ahead = self.band_blocked(obs, s_front - 1.0, s_front + LOOKAHEAD, self.offset)
            if len(ahead) == 0:
                ahead = self.band_blocked(obs, s_front - 1.0, s_front + LOOKAHEAD, self.lane_offset)
            blocked_at = float(ahead[:, 0].min()) if len(ahead) else s_front + 5.0
            stop_dist = blocked_at - STOP_GAP - s_front
            speed_limits.append(math.sqrt(2 * A_BRAKE * max(0.0, stop_dist)))
        else:
            if abs(free_offset - self.target_offset) > 0.05:
                self.target_since = t
            self.target_offset = free_offset

        # ---------------- traffic lights ----------------
        light_dist, entry = self.light_stop(s_front, v)
        if entry is not None and entry["s"] - s_front < LIGHT_RANGE:
            speed_limits.append(LIGHT_APPROACH_SPEED / 3.6)
        if light_dist is not None:
            speed_limits.append(math.sqrt(2 * A_BRAKE * max(0.0, light_dist)))

        # ---------------- one state decision per step ----------------
        # whatever makes us stop first wins: a red light before the obstacle -> RED_LIGHT
        stopped = v < 0.3
        red_first = light_dist is not None and (stop_dist is None or light_dist <= stop_dist + 0.5)
        if red_first:
            if stopped and self.state != "RED_LIGHT":
                self.set_state("RED_LIGHT", f"{self.light} light at {entry['intersection']}")
        elif free_offset is None:
            if self.state != "BLOCKED" and stopped and stop_dist < 1.5:
                wx, wy = p.point_at(blocked_at, float(ahead[0, 1]) if len(ahead) else 0.0)
                self.set_state("BLOCKED", f"obstacle {blocked_at - s_front:.1f} m ahead at "
                                          f"({wx:.1f}, {wy:.1f}), no free lane")
        else:
            if self.state == "RED_LIGHT":
                self.set_state("FOLLOW", "light is green")
            elif self.state == "BLOCKED":
                self.set_state("FOLLOW", "road ahead is free again")
            if abs(self.target_offset - self.lane_offset) > 0.1 and self.state == "FOLLOW":
                near = self.band_blocked(obs, s_car - REAR - 1.0, s_front + LOOKAHEAD, self.lane_offset)
                where = ""
                if len(near):
                    k = int(np.argmin(near[:, 0]))
                    wx, wy = p.point_at(near[k, 0], near[k, 1])
                    where = f" at ({wx:.1f}, {wy:.1f})"
                self.set_state("AVOID", f"offset {self.target_offset:+.1f} m to pass an obstacle{where}")
            elif (abs(self.target_offset - self.lane_offset) < 0.1 and abs(self.offset - self.lane_offset) < 0.3
                  and self.state == "AVOID"):
                self.set_state("FOLLOW", "back in lane")
        if self.state == "RED_LIGHT" and not red_first and free_offset is None:
            self.set_state("BLOCKED", "light is green but the road is blocked")

        # smooth sideways shift, proportional to the distance driven
        max_shift = OFFSET_RATE * max(v, 1.0) * self.dt
        self.offset += float(np.clip(self.target_offset - self.offset, -max_shift, max_shift))
        if abs(self.offset - self.lane_offset) > 0.3 or abs(self.target_offset - self.lane_offset) > 0.3:
            speed_limits.append(LANE_CHANGE_SPEED / 3.6)

        # ---------------- blocked road recovery ----------------
        if self.state == "BLOCKED" and t - self.state_since > BLOCK_WAIT:
            closed = p.blocked_lane_at(blocked_at if blocked_at else s_front + 5.0)
            self.blocked_segments.add(closed)
            self.event(f"{closed} is blocked: planning a detour")
            if self.keys_mode:
                new_path = self.plan_keys(x, y, wrap(yaw + math.pi))
            else:
                try:
                    new_path = self.map.plan_route((x, y, wrap(yaw + math.pi)), self.remaining_goals(),
                                                   self.blocked_segments)
                except ValueError as err:
                    self.event(f"detour planning failed: {err}")
                    new_path = None
            if new_path is None:
                self.set_state("STUCK", "no detour exists")
                return
            if not self.keys_mode:
                self.event(f"detour ({new_path.length:.0f} m): {new_path.describe()}")
            self.start_uturn(new_path, x, y, "the road is blocked")
            return

        # ---------------- curves and goal ----------------
        kappa = p.max_curvature(s_car, s_car + 25.0)
        if kappa > 1e-3:
            speed_limits.append(math.sqrt(A_LAT / kappa))
        goal_dist = p.length - s_car
        speed_limits.append(math.sqrt(2 * A_BRAKE * max(0.0, goal_dist - 1.0)))
        if goal_dist < 1.5 and v < 0.5:
            self.set_state("ARRIVED", "end of the road" if self.keys_mode else "reached the last point of the route")
        if self.paused:
            speed_limits.append(0.0)

        target_v = max(0.0, min(speed_limits))

        # ---------------- pure pursuit steering ----------------
        look = float(np.clip(3.5 + 0.6 * v, 4.5, 12.0))
        tx, ty = p.point_at(s_car + look, self.offset)
        dx, dy = tx - x, ty - y
        fwd = math.cos(yaw) * dx + math.sin(yaw) * dy
        left = -math.sin(yaw) * dx + math.cos(yaw) * dy
        alpha = math.atan2(left, fwd)
        delta = math.atan2(2 * WHEELBASE * math.sin(alpha), math.hypot(dx, dy))
        steer = -delta                                 # Webots: positive = right

        brake = 0.0
        if target_v < 0.05:
            brake = 1.0
        elif v > target_v + 1.0:
            brake = min(1.0, 0.3 * (v - target_v))
        self.drive(steer, target_v * 3.6, brake)

        if self.log_every and t >= self.log_next:
            while self.log_next <= t:
                self.log_next += self.log_every
            print(f"t={t:6.1f}s pos=({x:7.1f},{y:7.1f}) v={v * 3.6:5.1f}km/h s={s_car:6.1f}/{p.length:.0f}m "
                  f"offset={self.offset:+.1f} light={self.light} state={self.state}"
                  + (f" next={self.next_turn}" if self.keys_mode else ""), flush=True)
        if self.steps % 10 == 0:
            self.draw(obs, s_car)

    def lidar_front_min(self):
        r = np.asarray(self.lidar.getRangeImage(), dtype=float)
        front = np.abs(self.beam_angles) < math.radians(60)
        vals = r[front & np.isfinite(r)]
        return float(vals.min()) if len(vals) else float("inf")

    def drive(self, steer, kmh, brake=0.0):
        steer = float(np.clip(steer, -MAX_STEER, MAX_STEER))
        self.steering += float(np.clip(steer - self.steering, -0.05, 0.05))
        self.car.setSteeringAngle(self.steering)
        self.car.setCruisingSpeed(kmh)
        self.car.setBrakeIntensity(brake)

    def draw(self, obs, s_car):
        """Left: traffic-light camera with detected lamps. Right: route-frame obstacle view."""
        d = self.display
        w, h = d.getWidth(), d.getHeight()
        canvas = np.zeros((h, w, 3), np.uint8)
        half = w // 2
        sx, sy = half / self.tl_cam.getWidth(), h / self.tl_cam.getHeight()
        if self.camera_on and self.tl_cam.getImage():
            img = np.frombuffer(self.tl_cam.getImage(), np.uint8).reshape(
                self.tl_cam.getHeight(), self.tl_cam.getWidth(), 4)[:, :, 2::-1]
            canvas[:, :half] = cv2.resize(img, (half, h))
        for colour, cx, cy, _ in self.lamps:
            c = {"red": (255, 0, 0), "amber": (255, 180, 0), "green": (0, 255, 0)}[colour]
            cv2.circle(canvas, (int(cx * sx), int(cy * sy)), 4, c, 1)
        # route frame: up = along the route, 0.25 m per pixel sideways
        scale = h / 40.0
        right = canvas[:, half:]
        cx = half // 2
        for off in (self.path.half_width, -self.path.half_width, 0.0):
            col = int(cx - off * scale)
            if 0 <= col < half:
                right[:, col] = (90, 90, 90) if off else (200, 200, 0)
        for s_p, l_p in obs:
            r_ = int(h - 1 - (s_p - s_car + 5) * scale)
            c_ = int(cx - l_p * scale)
            if 0 <= r_ < h and 0 <= c_ < half:
                right[r_, c_] = (255, 60, 60)
        car_c = int(cx - self.offset * scale)
        cv2.rectangle(right, (car_c - int(HALF_WIDTH * scale), int(h - 1 - (5 + FRONT) * scale)),
                      (car_c + int(HALF_WIDTH * scale), int(h - 1 - (5 - REAR) * scale)), (0, 200, 255), 1)
        colour = {"FOLLOW": (0, 255, 0), "AVOID": (255, 160, 0), "BLOCKED": (255, 0, 0),
                  "UTURN": (255, 0, 255), "RED_LIGHT": (255, 0, 0), "ARRIVED": (255, 255, 255),
                  "STUCK": (128, 0, 0)}.get(self.state, (255, 255, 255))
        canvas[:4, :] = colour
        if self.keys_mode:
            label = "STOPPED" if self.paused else f"NEXT: {self.next_turn.upper()}"
            cv2.putText(canvas, label, (4, h - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 0), 3)
            cv2.putText(canvas, label, (4, h - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1)
        ref = d.imageNew(canvas.tobytes(), Display.RGB, w, h)
        d.imagePaste(ref, 0, 0, False)
        d.imageDelete(ref)

    def run(self):
        sim_duration = float(os.environ.get("SIM_DURATION", "0"))
        self.log_every = float(os.environ.get("LOG_EVERY", "0"))
        if self.keys_mode:
            print("Keyboard driving: click the 3D view, then use the arrow keys.\n"
                  "  Left / Right / Up : turn left / right / go straight at the next intersection\n"
                  "  Down              : turn around (three-point turn)\n"
                  "  Space             : stop / drive on\n"
                  "(set ROUTE=\"x,y;x,y\" instead to let the planner drive to points)", flush=True)
        while self.car.step() != -1:
            self.steps += 1
            self.step()
            if sim_duration and self.car.getTime() >= sim_duration:
                break
        x, y, _ = self.pose()
        print(f"DONE t={self.car.getTime():.1f}s state={self.state} pos=({x:.1f},{y:.1f})", flush=True)


def parse_key_script(text):
    """KEY_SCRIPT="12:left;40:space" presses keys at those simulated times (for tests)."""
    if not text:
        return []
    out = []
    for item in text.split(";"):
        if item.strip():
            when, key = item.split(":")
            key = key.strip().lower()
            out.append((float(when), {"up": "straight", "down": "turn around"}.get(key, key)))
    return sorted(out)


def parse_route(text):
    if not text:
        return None
    return [tuple(float(v) for v in p.split(",")) for p in text.split(";") if p.strip()]


if __name__ == "__main__":
    RouteDriver().run()
