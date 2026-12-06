"""Test-only supervisor: reports whether the car touched any barrel/cone and how close it came."""
import math, os
import numpy as np
from controller import Supervisor

sup = Supervisor()
ts = int(sup.getBasicTimeStep())
duration = float(os.environ.get("SIM_DURATION", "60"))
sup.step(ts)
children = sup.getRoot().getField("children")
car, obstacles = None, []
for i in range(children.getCount()):
    n = children.getMFNode(i)
    t = n.getTypeName()
    if t == "BmwX5":
        car = n
    elif t in ("OilBarrel", "TrafficCone"):
        radius = 0.3 if t == "OilBarrel" else 0.2
        obstacles.append({"name": n.getField("name").getSFString(), "node": n, "start": np.array(n.getPosition()),
                          "r": radius, "min_clear": 1e9})
# BmwX5 origin = rear axle centre. Body approx x in [-1.0, 3.9], y in [-1.0, 1.0]
XMIN, XMAX, YHALF = -1.0, 3.9, 1.0
path = []
rec_from = float(os.environ.get("RECORD_FROM", "-1")); rec_to = float(os.environ.get("RECORD_TO", "1e9"))
recording = False
while sup.step(ts) != -1:
    if rec_from >= 0 and recording is False and sup.getTime() >= rec_from:
        speed = int(os.environ.get("MOVIE_SPEED", "1"))      # 2 = video plays twice as fast
        sup.movieStartRecording(os.environ["MOVIE_OUT"], 960, 540, 0, 90, speed, False); recording = True
    if recording is True and sup.getTime() >= rec_to:
        sup.movieStopRecording(); recording = None
        while not sup.movieIsReady(): sup.step(ts)
        print("EVAL movie failed" if sup.movieFailed() else "EVAL movie saved", flush=True)
    c = np.array(car.getPosition()); R = np.array(car.getOrientation()).reshape(3, 3)
    if int(sup.getTime() * 1000) % 500 == 0:
        path.append(c[:2].round(2).tolist())
    for o in obstacles:
        p = np.array(o["node"].getPosition())
        local = R.T @ (p - c)
        dx = max(XMIN - local[0], 0, local[0] - XMAX); dy = max(abs(local[1]) - YHALF, 0)
        o["min_clear"] = min(o["min_clear"], math.hypot(dx, dy) - o["r"])
    if sup.getTime() >= duration:
        break
print("EVAL obstacles the car came within 3 m of:")
hits = 0
for o in obstacles:
    moved = np.linalg.norm(np.array(o["node"].getPosition())[:2] - o["start"][:2])
    if o["min_clear"] < 3 or moved > 0.05:
        hit = moved > 0.05 or o["min_clear"] <= 0.02
        hits += hit
        print(f"EVAL  {o['name']:28s} clearance={o['min_clear']:5.2f}m moved={moved:5.2f}m {'HIT' if hit else 'ok'}")
print(f"EVAL hits={hits} final_pos={np.array(car.getPosition())[:2].round(1).tolist()}")
open(os.environ.get("PATH_OUT", "/dev/null"), "w").write(repr(path))
sup.simulationQuit(0)
