#!/usr/bin/env python3
"""Generate a deterministic 12m x 12m arena map with a center pillar and east docking bay."""
from pathlib import Path

WIDTH, HEIGHT = 240, 240
RES = 0.05  # m/px
OUT_DIR = Path("src/berth_bringup/maps")
OUT_DIR.mkdir(parents=True, exist_ok=True)

grid = bytearray([254] * (WIDTH * HEIGHT))

for row in range(HEIGHT):
    y = (HEIGHT - 1 - row + 0.5) * RES
    for col in range(WIDTH):
        x = (col + 0.5) * RES
        outer_wall = row < 3 or row >= HEIGHT - 3 or col < 3 or col >= WIDTH - 3
        center_pillar = 5.0 <= x <= 5.6 and 5.6 <= y <= 6.4
        dock_walls = 10.2 <= x <= 11.85 and (5.10 <= y <= 5.25 or 6.75 <= y <= 6.90)
        if outer_wall or center_pillar or dock_walls:
            grid[row * WIDTH + col] = 0

with open(OUT_DIR / "arena.pgm", "wb") as f:
    f.write(f"P5\n{WIDTH} {HEIGHT}\n255\n".encode("ascii"))
    f.write(grid)

(OUT_DIR / "arena.yaml").write_text(
    "image: arena.pgm\n"
    "mode: trinary\n"
    f"resolution: {RES}\n"
    "origin: [0.0, 0.0, 0.0]\n"
    "negate: 0\n"
    "occupied_thresh: 0.65\n"
    "free_thresh: 0.25\n",
    encoding="ascii",
)
print(f"Wrote {OUT_DIR / 'arena.pgm'} and {OUT_DIR / 'arena.yaml'}")
