"""Webots controller "lane_follow_avoid" (module 6: lane following + obstacle avoidance).

Webots only lists controllers found in controllers/<name>/<name>.py, so this file
just starts the real code in 6_lane_follow_obstacle_avoidance/lane_follow_avoid.py.
Edit that file.
"""

import os
import runpy
import sys

SRC = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                    "..", "..", "6_lane_follow_obstacle_avoidance"))
sys.path.insert(0, SRC)
runpy.run_path(os.path.join(SRC, "lane_follow_avoid.py"), run_name="__main__")
