#!/usr/bin/env python3
"""Generate matching 2D occupancy grid and Gazebo Harmonic SDF world."""
from pathlib import Path

WIDTH, HEIGHT = 240, 240
RES = 0.05  # m/px (12m x 12m arena)
WALL_HEIGHT = 1.0

# (name, x_min, y_min, x_max, y_max)
BOXES = [
    ("wall_south", 0.0, 0.0, 12.0, 0.15),
    ("wall_north", 0.0, 11.85, 12.0, 12.0),
    ("wall_west", 0.0, 0.0, 0.15, 12.0),
    ("wall_east", 11.85, 0.0, 12.0, 12.0),
    ("center_pillar", 5.0, 5.6, 5.6, 6.4),
    ("dock_south", 10.2, 5.10, 11.85, 5.25),
    ("dock_north", 10.2, 6.75, 11.85, 6.90),
]

MAP_DIR = Path("src/berth_bringup/maps")
WORLD_DIR = Path("src/berth_bringup/worlds")
MAP_DIR.mkdir(parents=True, exist_ok=True)
WORLD_DIR.mkdir(parents=True, exist_ok=True)

grid = bytearray([254] * (WIDTH * HEIGHT))
for row in range(HEIGHT):
    y = (HEIGHT - 1 - row + 0.5) * RES
    for col in range(WIDTH):
        x = (col + 0.5) * RES
        if any(x0 <= x <= x1 and y0 <= y <= y1 for _, x0, y0, x1, y1 in BOXES):
            grid[row * WIDTH + col] = 0

with open(MAP_DIR / "arena.pgm", "wb") as f:
    f.write(f"P5\n{WIDTH} {HEIGHT}\n255\n".encode("ascii"))
    f.write(grid)

(MAP_DIR / "arena.yaml").write_text(
    "image: arena.pgm\n"
    "mode: trinary\n"
    f"resolution: {RES}\n"
    "origin: [0.0, 0.0, 0.0]\n"
    "negate: 0\n"
    "occupied_thresh: 0.65\n"
    "free_thresh: 0.25\n",
    encoding="ascii",
)

models_xml = []
for name, x0, y0, x1, y1 in BOXES:
    cx, cy = 0.5 * (x0 + x1), 0.5 * (y0 + y1)
    sx, sy = x1 - x0, y1 - y0
    models_xml.append(
        f"""    <model name="{name}">
      <static>true</static>
      <pose>{cx:.3f} {cy:.3f} {0.5 * WALL_HEIGHT:.3f} 0 0 0</pose>
      <link name="link">
        <collision name="col">
          <geometry><box><size>{sx:.3f} {sy:.3f} {WALL_HEIGHT:.3f}</size></box></geometry>
        </collision>
        <visual name="vis">
          <geometry><box><size>{sx:.3f} {sy:.3f} {WALL_HEIGHT:.3f}</size></box></geometry>
        </visual>
      </link>
    </model>"""
    )

sdf = f"""<?xml version="1.0"?>
<sdf version="1.10">
  <world name="arena">
    <physics name="1ms" type="ignored">
      <max_step_size>0.002</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>

    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>

    <light type="directional" name="sun">
      <pose>0 0 10 0 0 0</pose>
      <direction>-0.3 -0.2 -1</direction>
    </light>

    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="col">
          <geometry><plane><normal>0 0 1</normal><size>20 20</size></plane></geometry>
          <surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface>
        </collision>
        <visual name="vis">
          <geometry><plane><normal>0 0 1</normal><size>20 20</size></plane></geometry>
        </visual>
      </link>
    </model>

{chr(10).join(models_xml)}
  </world>
</sdf>
"""
(WORLD_DIR / "arena.sdf").write_text(sdf, encoding="ascii")
print(f"Wrote {MAP_DIR / 'arena.pgm'}, {MAP_DIR / 'arena.yaml'}, and {WORLD_DIR / 'arena.sdf'}")