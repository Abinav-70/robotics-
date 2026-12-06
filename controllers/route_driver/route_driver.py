"""Webots controller "route_driver" (module 7: routes, traffic lights, keyboard turns).

Webots only lists controllers found in controllers/<name>/<name>.py, so this file
just starts the real code in 7_route_planning/route_driver.py. Edit that file.
"""

import os
import runpy
import sys

SRC = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                    "..", "..", "7_route_planning"))
sys.path.insert(0, SRC)
runpy.run_path(os.path.join(SRC, "route_driver.py"), run_name="__main__")
