"""Usage (sim's Python): cd /sim_ws/src/roboracer_sim && .venv/bin/python export_sim_waypoints.py <track> <out.csv>"""

import sys

import numpy as np
from roboracer_sim.tracks.loader import load_track

track, output = sys.argv[1], sys.argv[2]
points = load_track(track).reference_line.points
np.savetxt(output, points, delimiter=",", fmt="%.4f")
print(f"{len(points)} waypoints from {track} -> {output}")
