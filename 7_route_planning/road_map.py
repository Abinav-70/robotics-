"""Road map built from the Webots world file + route planner (Dijkstra).

The world file already describes every road piece (StraightRoadSegment,
CurvedRoadSegment, RoadIntersection) with its position, rotation, length or
radius. This module turns those pieces into a small "HD map":

  * a LANE is one road segment driven in one direction (two per segment),
    stored as its centre line sampled every 0.5 m in the direction of travel.
    The car drives on the right of that centre line (right-hand traffic).
  * a CONNECTOR joins the end of one lane to the start of the next one:
    either directly (two segments that touch) or with a smooth curve through
    an intersection (straight on, left or right turn; no U-turns).
  * plan_route() runs Dijkstra on that graph and returns a Path: one long
    polyline the controller can follow, plus the intersections it crosses.

Coordinates are Webots world coordinates: x east, y north, yaw 0 = +x.
"""

import heapq
import math
import re

import numpy as np

STEP = 0.5               # m between polyline samples
JOIN_DIST = 1.5          # m, segment ends closer than this are connected
INTERSECTION_ARM = 19.5  # m from intersection centre to where a road starts


# ----------------------------------------------------------------------------
# Parsing the .wbt file
# ----------------------------------------------------------------------------
def _top_level_nodes(text, types):
    """Yield (type, body) for top-level nodes of the given types."""
    pattern = re.compile(r"^(?:DEF \w+ )?(%s) \{\n(.*?)^\}" % "|".join(types), re.M | re.S)
    for m in pattern.finditer(text):
        yield m.group(1), m.group(2)


def _field(body, name, default=None, cast=float, count=1):
    m = re.search(r"^  %s ([^\n\[]+)$" % name, body, re.M)  # 2-space indent = own field
    if not m:
        return default
    values = m.group(1).split()
    if cast is str:
        return m.group(1).strip().strip('"')
    values = [cast(v) for v in values[:count]]
    return values[0] if count == 1 else values


def _yaw(body):
    axis_angle = _field(body, "rotation", None, float, 4)
    if axis_angle is None:
        return 0.0
    return axis_angle[3] * (1 if axis_angle[2] >= 0 else -1)


def wrap(angle):
    return (angle + math.pi) % (2 * math.pi) - math.pi


class Lane:
    def __init__(self, lid, segment, points, width, lanes_per_side):
        self.id = lid                    # e.g. "road(7)+"  (+ = drawn direction)
        self.segment = segment           # segment name, used to block a road
        self.points = points             # (N,2) centre line in travel direction
        d = np.diff(points, axis=0)
        self.headings = np.append(np.arctan2(d[:, 1], d[:, 0]), math.atan2(d[-1, 1], d[-1, 0]))
        self.length = float(np.sum(np.hypot(d[:, 0], d[:, 1])))
        self.half_width = width / 2
        self.lane_width = width / (2 * lanes_per_side)
        self.is_connector = False
        self.intersection = None         # for connectors: intersection name


class RoadMap:
    def __init__(self, world_file):
        text = open(world_file, encoding="utf-8").read()
        self.lanes = {}
        self.intersections = {}          # name -> centre (x, y)
        self._build_segments(text)
        self._build_connections()
        self.lit_lanes = self._find_traffic_lights(text)

    # ------------------------------------------------------------------
    def _build_segments(self, text):
        for kind, body in _top_level_nodes(text, ["StraightRoadSegment", "CurvedRoadSegment", "RoadIntersection"]):
            tx, ty, _ = _field(body, "translation", [0, 0, 0], float, 3)
            yaw = _yaw(body)
            name = _field(body, "name", None, str) or {"StraightRoadSegment": "road",
                                                       "CurvedRoadSegment": "road",
                                                       "RoadIntersection": "road intersection"}[kind]
            if kind == "RoadIntersection":
                self.intersections[name] = np.array([tx, ty])
                continue
            width = _field(body, "width", 7.0)
            lanes = int(_field(body, "numberOfLanes", 2))
            if kind == "StraightRoadSegment":
                length = _field(body, "length", 10.0)
                s = np.linspace(0, length, max(2, int(length / STEP) + 1))
                local = np.stack([s, np.zeros_like(s)], axis=1)
            else:
                radius = _field(body, "curvatureRadius", 10.0)
                total = _field(body, "totalAngle", math.pi / 2)
                phi = np.linspace(0, total, max(2, int(radius * total / STEP) + 1))
                local = np.stack([radius * np.cos(phi), radius * np.sin(phi)], axis=1)
            c, s_ = math.cos(yaw), math.sin(yaw)
            pts = local @ np.array([[c, s_], [-s_, c]]) + [tx, ty]
            self.lanes[name + "+"] = Lane(name + "+", name, pts, width, lanes // 2)
            self.lanes[name + "-"] = Lane(name + "-", name, pts[::-1].copy(), width, lanes // 2)

    def _build_connections(self):
        self.next = {lid: [] for lid in self.lanes}
        roads = [l for l in self.lanes.values()]
        for a in roads:
            end, h_end = a.points[-1], a.headings[-1]
            for b in roads:
                if b.segment == a.segment:
                    continue
                start, h_start = b.points[0], b.headings[0]
                gap = np.linalg.norm(start - end)
                if gap < JOIN_DIST and abs(wrap(h_start - h_end)) < math.radians(30):
                    self.next[a.id].append(b.id)          # roads simply touch
                    continue
                # both ends at the same intersection -> make a connector curve
                for iname, centre in self.intersections.items():
                    if (abs(np.linalg.norm(end - centre) - INTERSECTION_ARM) < JOIN_DIST and
                            abs(np.linalg.norm(start - centre) - INTERSECTION_ARM) < JOIN_DIST):
                        turn = wrap(h_start - h_end)
                        if abs(turn) > math.radians(150):
                            continue                       # no U-turns in an intersection
                        cid = f"{a.id}>{b.id}"
                        pts = _bezier(end, h_end, start, h_start)
                        conn = Lane(cid, iname, pts, 2 * a.half_width, int(round(a.half_width / a.lane_width)))
                        conn.is_connector = True
                        conn.intersection = iname
                        conn.turn = "straight" if abs(turn) < 0.5 else ("left" if turn > 0 else "right")
                        conn.source, conn.target = a.id, b.id
                        self.lanes[cid] = conn
                        self.next[a.id].append(cid)
                        self.next[cid] = [b.id]

    def _find_traffic_lights(self, text):
        """Which incoming lanes have a traffic light in front of them.

        CrossRoadsTrafficLight sits in the middle of an intersection and
        controls every approach. A single GenericTrafficLight controls the
        approach it stands just past and to the right of.
        """
        incoming = {}  # intersection -> [lane ids ending there]
        for cid, lane in self.lanes.items():
            if lane.is_connector:
                incoming.setdefault(lane.intersection, set()).add(cid.split(">")[0])
        lit = {}
        for kind, body in _top_level_nodes(text, ["CrossRoadsTrafficLight", "GenericTrafficLight"]):
            x, y, _ = _field(body, "translation", [0, 0, 0], float, 3)
            p = np.array([x, y])
            iname = min(self.intersections, key=lambda n: np.linalg.norm(self.intersections[n] - p))
            if kind == "CrossRoadsTrafficLight":
                for lid in incoming[iname]:
                    lit[lid] = kind
                continue
            best = None
            for lid in incoming[iname]:
                lane = self.lanes[lid]
                h = lane.headings[-1]
                d = p - lane.points[-1]
                ahead = math.cos(h) * d[0] + math.sin(h) * d[1]
                left = -math.sin(h) * d[0] + math.cos(h) * d[1]
                if -2 < ahead < 25 and left < 0 and (best is None or -left < best[0]):
                    best = (-left, lid)
            if best:
                lit[best[1]] = kind
        return lit

    # ------------------------------------------------------------------
    def locate(self, x, y, yaw=None, max_heading_error=math.radians(60), exclude_connectors=True):
        """Best (lane, index) for a pose: nearest lane whose direction matches yaw."""
        best = None
        for lane in self.lanes.values():
            if exclude_connectors and lane.is_connector:
                continue
            d = np.hypot(lane.points[:, 0] - x, lane.points[:, 1] - y)
            i = int(np.argmin(d))
            if d[i] > lane.half_width + 1.0:
                continue
            if yaw is not None and abs(wrap(lane.headings[i] - yaw)) > max_heading_error:
                continue
            # prefer the lane whose right-hand side we are on
            lateral = _lateral(lane, i, x, y)
            score = d[i] + (0 if lateral <= 0.5 else 5)
            if best is None or score < best[0]:
                best = (score, lane.id, i)
        if best is None and exclude_connectors:
            # e.g. the car starts in the middle of an intersection
            return self.locate(x, y, yaw, max_heading_error, exclude_connectors=False)
        if best is None:
            raise ValueError(f"({x:.1f}, {y:.1f}) is not on a road")
        return best[1], best[2]

    def plan_route(self, start_pose, goals, blocked_segments=()):
        """Plan from start_pose (x, y, yaw) through every goal (x, y) in order."""
        lane_id, idx = self.locate(*start_pose)
        pieces, goal_ends = [], []
        for gx, gy in goals:
            g_lane, g_idx = self._goal_lane(gx, gy, lane_id, idx, blocked_segments)
            route = self._dijkstra(lane_id, idx, g_lane, g_idx, blocked_segments)
            if route is None:
                return None
            pieces.extend(route)
            goal_ends.append(len(pieces))
            lane_id, idx = g_lane, g_idx
        path = Path(self, pieces)
        # distance along the path at which each goal is reached
        n_points = 0
        for k, (lid, a, b) in enumerate(pieces):
            n_points += (b - a) - (1 if k and a == 0 else 0)
            if k + 1 in goal_ends:
                path.goal_s.append(float(path.s[min(n_points, len(path.s)) - 1]))
        path.goals = list(goals)
        return path

    def nearest_index(self, lane_id, x, y):
        pts = self.lanes[lane_id].points
        return int(np.argmin(np.hypot(pts[:, 0] - x, pts[:, 1] - y)))

    def available_turns(self, lane_id, blocked=()):
        """Turns ('left', 'straight', 'right') possible at the end of a road lane."""
        return [self.lanes[n].turn for n in self.next[lane_id]
                if self.lanes[n].is_connector and not self.is_blocked(n, blocked)]

    def plan_turns(self, lane_id, idx, turns, blocked=()):
        """Drive on from (lane_id, idx), taking `turns` at the next intersections in order.

        Used for keyboard driving: there is no destination, only the turn the driver
        picked for each coming intersection. If a turn is not possible there (or that
        road is closed) we go straight, else right, else left. Roads that simply join
        without an intersection need no turn. The path ends one road after the last turn.
        Returns (path, turns actually taken).
        """
        pieces = [(lane_id, idx, len(self.lanes[lane_id].points))]
        cur, turns, taken = lane_id, list(turns), []
        for _ in range(40):                                # safety limit
            options = [n for n in self.next[cur] if not self.is_blocked(n, blocked)]
            if not options:
                break                                       # dead end
            if self.lanes[cur].is_connector or not self.lanes[options[0]].is_connector:
                cur = options[0]                            # leave the intersection / roads just join
            else:
                if not turns:
                    break
                want = turns.pop(0)
                by_turn = {self.lanes[n].turn: n for n in options}
                for t in (want, "straight", "right", "left"):
                    if t in by_turn:
                        cur = by_turn[t]
                        taken.append(t)
                        break
            pieces.append((cur, 0, len(self.lanes[cur].points)))
        path = Path(self, pieces)
        path.goals = []
        return path, taken

    def is_blocked(self, lane_id, blocked):
        """blocked holds lane ids (one direction) or segment names (whole road)."""
        lane = self.lanes[lane_id]
        if lane_id in blocked or lane.segment in blocked:
            return True
        return lane.is_connector and lane.target in blocked   # a turn into a closed lane

    def _goal_lane(self, gx, gy, start_lane, start_idx, blocked):
        options = []
        for lane in self.lanes.values():
            if lane.is_connector or self.is_blocked(lane.id, blocked):
                continue
            d = np.hypot(lane.points[:, 0] - gx, lane.points[:, 1] - gy)
            i = int(np.argmin(d))
            if d[i] < lane.half_width + 1.0:
                options.append((_lateral(lane, i, gx, gy) > 0.5, d[i], lane.id, i))
        if not options:
            raise ValueError(f"goal ({gx:.1f}, {gy:.1f}) is not on a road")
        # the car always ends in its own (right-hand) lane, so either direction of
        # the road works: take the one that gives the shortest drive
        best = None
        for _, _, lid, i in options:
            r = self._dijkstra(start_lane, start_idx, lid, i, blocked)
            if r is not None:
                cost = sum(b - a for _, a, b in r)
                if best is None or cost < best[0]:
                    best = (cost, lid, i)
        if best is None:
            raise ValueError("goal not reachable")
        return best[1], best[2]

    def _dijkstra(self, start_lane, start_idx, goal_lane, goal_idx, blocked):
        """Shortest route. Returns [(lane_id, from_idx, to_idx), ...] or None.

        Graph nodes are lanes; the cost of a node is the distance driven to reach
        its first point. "GOAL" is a virtual node reached from goal_lane.
        """
        if start_lane == goal_lane and goal_idx >= start_idx:
            return [(start_lane, start_idx, goal_idx + 1)]
        first = (len(self.lanes[start_lane].points) - 1 - start_idx) * STEP
        queue = [(first, nid, "START") for nid in self.next[start_lane]]
        heapq.heapify(queue)
        parent = {}
        while queue:
            cost, lid, prev = heapq.heappop(queue)
            if lid in parent:
                continue
            parent[lid] = prev
            if lid == "GOAL":
                break
            if lid == goal_lane:
                heapq.heappush(queue, (cost + goal_idx * STEP, "GOAL", lid))
                continue
            lane = self.lanes[lid]
            for nid in self.next.get(lid, []):
                if self.is_blocked(nid, blocked) and nid != goal_lane:
                    continue
                if nid not in parent:
                    heapq.heappush(queue, (cost + lane.length, nid, lid))
        if "GOAL" not in parent:
            return None
        chain = [parent["GOAL"]]
        while parent[chain[-1]] != "START":
            chain.append(parent[chain[-1]])
        chain.reverse()
        out = [(start_lane, start_idx, len(self.lanes[start_lane].points))]
        for k, lid in enumerate(chain):
            n = len(self.lanes[lid].points)
            out.append((lid, 1, goal_idx + 1 if k == len(chain) - 1 else n))
        return out


def _lateral(lane, i, x, y):
    """Signed distance of (x, y) from the lane centre line, + = left of travel."""
    h = lane.headings[i]
    dx, dy = x - lane.points[i, 0], y - lane.points[i, 1]
    return -math.sin(h) * dx + math.cos(h) * dy


def _bezier(p0, h0, p3, h3, n=None):
    chord = np.linalg.norm(p3 - p0)
    k = 0.39 * chord if abs(wrap(h3 - h0)) > 0.3 else chord / 3
    p1 = p0 + k * np.array([math.cos(h0), math.sin(h0)])
    p2 = p3 - k * np.array([math.cos(h3), math.sin(h3)])
    n = n or max(4, int(chord * 1.4 / STEP))
    t = np.linspace(0, 1, n)[:, None]
    return ((1 - t) ** 3) * p0 + 3 * ((1 - t) ** 2) * t * p1 + 3 * (1 - t) * t ** 2 * p2 + t ** 3 * p3


class Path:
    """A planned route: one polyline (road centre, in travel direction) + metadata."""

    def __init__(self, road_map, pieces):
        pts, lane_of_point, segs = [], [], []
        for lid, a, b in pieces:
            lane = road_map.lanes[lid]
            chunk = lane.points[a:b]
            if pts and len(chunk):
                # where two lanes join, their end points can overlap or sit a few cm
                # apart sideways; a 10 cm jog reads as a hairpin to the curve speed
                # limit, so skip new points that are close to or behind the last one
                last = np.asarray(pts[-1])
                h = math.atan2(*(last - pts[-2])[::-1]) if len(pts) > 1 else None
                k = 0
                while k < len(chunk) - 1:
                    d = chunk[k] - last
                    behind = h is not None and math.cos(h) * d[0] + math.sin(h) * d[1] < 0.3
                    if np.hypot(*d) >= 0.3 and not behind:
                        break
                    k += 1
                chunk = chunk[k:]
            pts.extend(chunk)
            lane_of_point.extend([lid] * len(chunk))
        self.points = np.array(pts)
        self.lane_ids = lane_of_point
        d = np.diff(self.points, axis=0)
        seg_len = np.hypot(d[:, 0], d[:, 1])
        self.s = np.concatenate([[0.0], np.cumsum(seg_len)])
        self.headings = np.append(np.arctan2(d[:, 1], d[:, 0]), math.atan2(d[-1, 1], d[-1, 0]))
        self.length = float(self.s[-1])
        # curvature (1/m) for speed planning
        # heading change over the next 2 m of road: a sideways jog of a few cm where
        # two lanes join turns one way then back, and cancels out; real bends remain
        j = np.minimum(np.searchsorted(self.s, self.s + 2.0), len(self.s) - 1)
        dh = np.array([wrap(h) for h in self.headings[j] - self.headings])
        self.curvature = np.abs(dh) / np.maximum(self.s[j] - self.s, 0.5)
        self.road_map = road_map
        self.lanes_in_order = [lid for lid, _, _ in pieces]
        self.segments = [road_map.lanes[lid].segment for lid in self.lanes_in_order]
        self.half_width = road_map.lanes[pieces[0][0]].half_width
        self.lane_width = road_map.lanes[pieces[0][0]].lane_width
        # where each intersection starts along the path (stop line)
        self.intersection_entries = []
        for i in range(1, len(self.lane_ids)):
            lane = road_map.lanes[self.lane_ids[i]]
            if lane.is_connector and not road_map.lanes[self.lane_ids[i - 1]].is_connector:
                incoming = self.lane_ids[i - 1]
                self.intersection_entries.append({
                    "s": float(self.s[i]), "intersection": lane.intersection, "turn": lane.turn,
                    "incoming": incoming, "has_light": incoming in road_map.lit_lanes})
        self.goal_s = []

    def project(self, x, y, hint=None, window=40):
        """(index, s, lateral) of the closest path point; lateral + = left."""
        if hint is None:
            lo, hi = 0, len(self.points)
        else:
            lo, hi = max(0, hint - window), min(len(self.points), hint + window * 3)
        d = np.hypot(self.points[lo:hi, 0] - x, self.points[lo:hi, 1] - y)
        i = lo + int(np.argmin(d))
        h = self.headings[i]
        dx, dy = x - self.points[i, 0], y - self.points[i, 1]
        lateral = -math.sin(h) * dx + math.cos(h) * dy
        return i, float(self.s[i] + math.cos(h) * dx + math.sin(h) * dy), lateral

    def point_at(self, s, offset=0.0):
        """World (x, y) at distance s along the path, shifted `offset` m to the left."""
        s = float(np.clip(s, 0, self.length))
        i = int(np.searchsorted(self.s, s))
        i = min(max(i, 1), len(self.s) - 1)
        t = (s - self.s[i - 1]) / max(self.s[i] - self.s[i - 1], 1e-9)
        p = self.points[i - 1] + t * (self.points[i] - self.points[i - 1])
        h = self.headings[i - 1]
        return p + offset * np.array([-math.sin(h), math.cos(h)])

    def max_curvature(self, s_from, s_to):
        mask = (self.s >= s_from) & (self.s <= s_to)
        return float(self.curvature[mask].max()) if mask.any() else 0.0

    def segment_at(self, s):
        i = min(int(np.searchsorted(self.s, s)), len(self.lane_ids) - 1)
        return self.road_map.lanes[self.lane_ids[i]].segment

    def blocked_lane_at(self, s):
        """Which lane to close when the road is blocked at s.

        On a normal road: that lane (one direction only). Inside an intersection
        the obstacle usually sits in the mouth of the road we turn into, so close
        that road; if it is right at the entry, close only this turn.
        """
        i = min(int(np.searchsorted(self.s, s)), len(self.lane_ids) - 1)
        lane = self.road_map.lanes[self.lane_ids[i]]
        if not lane.is_connector:
            return lane.id
        idx = np.flatnonzero(np.array(self.lane_ids) == lane.id)
        frac = (s - self.s[idx[0]]) / max(1e-6, self.s[idx[-1]] - self.s[idx[0]])
        return lane.target if frac > 0.4 else lane.id

    def describe(self):
        names, last = [], None
        for lid in self.lanes_in_order:
            lane = self.road_map.lanes[lid]
            label = f"{lane.intersection}: {lane.turn}" if lane.is_connector else lid
            if label != last:
                names.append(label)
                last = label
        return " -> ".join(names)


if __name__ == "__main__":
    # Print the lanes so you can pick route points:  python road_map.py [world.wbt]
    import os
    import sys
    world = sys.argv[1] if len(sys.argv) > 1 else os.path.join(
        os.path.dirname(os.path.abspath(__file__)), "..", "worlds", "city_route.wbt")
    m = RoadMap(world)
    print(f"{'lane':12s} {'from (x, y)':>18s} {'to (x, y)':>18s} {'length':>7s}  traffic light")
    for lid, lane in sorted(m.lanes.items()):
        if lane.is_connector:
            continue
        (x0, y0), (x1, y1) = lane.points[0], lane.points[-1]
        light = "yes" if lid in m.lit_lanes else ""
        print(f"{lid:12s} ({x0:7.1f}, {y0:7.1f})  ({x1:7.1f}, {y1:7.1f}) {lane.length:6.0f}m  {light}")
    print("\nintersections:", ", ".join(f"{n} at ({c[0]:.0f}, {c[1]:.0f})" for n, c in m.intersections.items()))
