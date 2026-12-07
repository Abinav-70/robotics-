"""Regenerate the module 7 test worlds from worlds/city_route.wbt.

    python tools/make_route_worlds.py

Every test world is city_route.wbt plus a supervisor robot "evaluator" (see
evaluator.py). Some also start the car somewhere else or use a chase camera
for recording videos. Edit city_route.wbt, then run this script.
"""

import math
import os
import shutil

HERE = os.path.dirname(os.path.abspath(__file__))
BASE = os.path.join(HERE, "..", "worlds", "city_route.wbt")
OUT = os.path.join(HERE, "worlds")

CAR_POSE = ("  translation -45.000000090289845 45.880000000000244 0.3990177533469382\n"
            "  rotation 4.777441093376443e-07 -6.338684462504224e-13 0.9999999999998859 3.14159\n")
EVALUATOR = 'Robot {\n  name "evaluator"\n  controller "<extern>"\n  supervisor TRUE\n}\n'

# name: (car x, y, heading) or None for the world's own start (in intersection(1), facing west)
WORLDS = {
    "route_eval.wbt": None,
    "route_eval_s4.wbt": (37.6, -92.3, 0.873),     # road(4), just before the big crossroads
    "route_eval_s7.wbt": (26.1, 41.9, 2.618),      # end of road(6), heading for road(7) and int(1)
}
VIDEO = {"route_video_s7.wbt": "route_eval_s7.wbt"}   # same start + chase camera
# same as the video world, with every barrel and cone (and the closed road) removed (the "ideal" drive)
CLEAR = {"route_video_s7_clear.wbt": "route_video_s7.wbt"}
OBSTACLES = ("OilBarrel {", "TrafficCone {")
# the sign standing in the middle of the closed road(8), part of the cone line
ROAD_SIGN = "  translation -45.1363 34.6769 "


def with_pose(src, pose):
    if pose is None:
        return src
    assert src.count(CAR_POSE) == 1, "car start pose not found in city_route.wbt"
    x, y, yaw = pose
    return src.replace(CAR_POSE, f"  translation {x} {y} 0.4\n  rotation 0 0 1 {yaw}\n")


def chase_camera(src, pose, back=16.0, height=10.5, pitch_deg=28.0):
    """Viewpoint behind and above the car that follows it ("Mounted Shot")."""
    x, y, yaw = pose
    pitch = math.radians(pitch_deg)
    # rotation = Rz(yaw) * Ry(pitch), as axis-angle
    cy, sy, cp, sp = math.cos(yaw), math.sin(yaw), math.cos(pitch), math.sin(pitch)
    r = [[cy * cp, -sy, cy * sp], [sy * cp, cy, sy * sp], [-sp, 0.0, cp]]
    angle = math.acos(max(-1.0, min(1.0, (r[0][0] + r[1][1] + r[2][2] - 1) / 2)))
    s = 2 * math.sin(angle)
    axis = ((r[2][1] - r[1][2]) / s, (r[0][2] - r[2][0]) / s, (r[1][0] - r[0][1]) / s)
    vp = (f"Viewpoint {{\n  orientation {axis[0]:.5f} {axis[1]:.5f} {axis[2]:.5f} {angle:.5f}\n"
          f"  position {x - back * cy:.2f} {y - back * sy:.2f} {height}\n"
          f"  near 1\n  follow \"vehicle\"\n  followType \"Mounted Shot\"\n")
    i = src.index("Viewpoint {")
    return src[:i] + vp + src[src.index("}", i):]


def without_obstacles(src):
    """Drop every top-level OilBarrel and TrafficCone node and the sign on the closed road."""
    out, skip = [], False
    lines = src.splitlines(keepends=True)
    for i, line in enumerate(lines):
        if not skip and (line.startswith(OBSTACLES) or
                         (line.startswith("OrderSign {") and lines[i + 1].startswith(ROAD_SIGN))):
            skip = True
        if not skip:
            out.append(line)
        elif line.rstrip("\n") == "}":
            skip = False
    return "".join(out)


def main():
    base = open(BASE, encoding="utf-8").read()
    # tests start the driver from outside Webots (tools/run_sim.sh), so the car is <extern> here
    assert base.count('controller "route_driver"') == 1, "car controller not found in city_route.wbt"
    base = base.replace('controller "route_driver"', 'controller "<extern>"')
    if not base.endswith("\n"):
        base += "\n"
    made = {}
    for name, pose in WORLDS.items():
        made[name] = with_pose(base, pose) + EVALUATOR
    for name, source in VIDEO.items():
        made[name] = chase_camera(made[source], WORLDS[source])
    for name, source in CLEAR.items():
        made[name] = without_obstacles(made[source])
    for name, text in made.items():
        with open(os.path.join(OUT, name), "w", encoding="utf-8") as f:
            f.write(text)
        print("wrote", os.path.join("tools", "worlds", name))
    # Webots keeps the overlay layout of a world (camera window hidden, small display) in a
    # hidden .wbproj file next to it: give the obstacle-free video world the same layout
    for name, source in CLEAR.items():
        view = os.path.join(OUT, "." + source.replace(".wbt", ".wbproj"))
        if os.path.exists(view):
            shutil.copyfile(view, os.path.join(OUT, "." + name.replace(".wbt", ".wbproj")))


if __name__ == "__main__":
    main()
