"""Export a roboracer_sim track's reference line as an x,y,z CSV (sim world frame).

Run with the sim's Python, e.g. in the sim container:
  cd /sim_ws/src/roboracer_sim && .venv/bin/python /path/to/export_sim_waypoints.py red_bull_ring out.csv
"""

import sys

import numpy as np
from roboracer_sim.tracks.loader import load_track

track, output = sys.argv[1], sys.argv[2]
points = load_track(track).reference_line.points
np.savetxt(output, points, delimiter=",", fmt="%.4f")
print(f"{len(points)} waypoints from {track} -> {output}")
