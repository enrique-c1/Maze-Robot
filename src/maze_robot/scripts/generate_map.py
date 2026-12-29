#!/usr/bin/env python3
"""Write a perfect occupancy-grid map of the maze.

Reads the ASCII maze from generate_maze.py (single source of truth) and writes
maps/maze_map_ideal.pgm + .yaml in the same format map_saver produces.
Run:  python3 src/maze_robot/scripts/generate_map.py
"""
import math
import os
import re

RES = 0.05   # meters per pixel (same as the SLAM map)
CELL = 1.0   # must match CELL in generate_maze.py

here = os.path.dirname(os.path.abspath(__file__))
src = open(os.path.join(here, "generate_maze.py")).read()
maze = re.search(r'MAZE = """(.*?)"""', src, re.S).group(1).strip("\n").split("\n")
rows, cols = len(maze), len(maze[0])
sr, sc = next((r, c) for r, line in enumerate(maze)
              for c, ch in enumerate(line) if ch == "S")

ox = (-sc - 0.5) * CELL                 # world x of the map's left edge
oy = (sr - rows + 0.5) * CELL           # world y of the map's bottom edge
W = round(cols * CELL / RES)
H = round(rows * CELL / RES)

pix = bytearray()
for i in range(H):                      # image row 0 is the top of the map
    y = oy + (H - i - 0.5) * RES
    r = math.floor(sr + 0.5 - y / CELL)
    for j in range(W):
        x = ox + (j + 0.5) * RES
        c = math.floor(x / CELL + sc + 0.5)
        pix.append(0 if maze[r][c] == "#" else 254)   # 0 = wall, 254 = free

out_dir = os.path.normpath(os.path.join(here, "..", "maps"))
os.makedirs(out_dir, exist_ok=True)
with open(os.path.join(out_dir, "maze_map_ideal.pgm"), "wb") as f:
    f.write(f"P5\n{W} {H}\n255\n".encode())
    f.write(bytes(pix))
with open(os.path.join(out_dir, "maze_map_ideal.yaml"), "w") as f:
    f.write(
        "image: maze_map_ideal.pgm\n"
        "mode: trinary\n"
        f"resolution: {RES}\n"
        f"origin: [{ox:.3f}, {oy:.3f}, 0]\n"
        "negate: 0\n"
        "occupied_thresh: 0.65\n"
        "free_thresh: 0.25\n"
    )

print(f"Wrote {out_dir}/maze_map_ideal.pgm/.yaml  ({W}x{H} px, origin ({ox}, {oy}))")