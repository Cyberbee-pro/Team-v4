#!/usr/bin/env python3
from pathlib import Path

WALL_H = 2.4384  # 8 ft in meters
WALL_T = 0.08  # 8 cm wall thickness

# 15x15 grid (top = y=15, bottom = y=0; left = x=0, right = x=15)
# Each '---' is a 1m horizontal wall; each '|' is a 1m vertical wall.
# S1..S6 mark survivor positions inside their cells.

MAZE_ASCII = """
+---+---+---+---+---+---+---+---+---+---+---+---+---+---+---+
|           |                                   |           |
+   +---+   +---+---+---+---+---+---+   +   +   +   +   +   +
|       |                           |   |   |   |   |   |   |
+   +   +   +---+---+---+---+   +   +---+   +   +---+   +   +
|   |               |           |           |           |   |
+   +---+---+---+   +   +---+   +---+---+---+---+---+---+   +
|               |   |       |                           |   |
+---+---+   +   +   +---+   +---+---+---+---+---+       +   +
|           |       |   |               |       |       |   |
+   +---+---+   +---+   +---+---+---+   +   +   +       +   +
|   |     S4            |           |   |   |   |    S6     |
+   +       +   +---+---+   +   +---+   +---+   +   +---+---+
|           |           |   |  S5                   |       |
+   +   +   +---+   +   +   +       +---+       +---+   +   +
|   |   |           |                   |               |   |
+   +   +---+---+   +   +---+       +   +---+---+   +---+   +
|           |   |   |   |           |           |   |       |
+---+---+   +   +   +---+   +---+---+   +---+   +   +   +---+
|           |   |   |       |       |       |   |   |       |
+   +---+---+   +   +   +---+   +   +---+---+   +   +---+   +
|               |       |       |           |           |   |
+   +---+---+---+---+---+   +---+---+---+   +---+---+---+   +
|   |      S1   |       |           |   |   |               |
+   +   +       +   +   +---+---+   +   +   +       +---+   +
|   |   |           |               |   |   | S3    |   |   |
+---+   +   +---+---+---+       +---+   +   +   +   +   +   +
|       |   |                S2                 |   |   |   |
+   +---+   +   +---+---+   +---+---+---+---+   +   +   +   +
|   |                   |                           |       |
+   +---+---+---+---+---+---+---+---+---+---+---+---+---+---+
""".strip('\n')


def parse_and_build(out_path: Path):
    lines = [line.rstrip() for line in MAZE_ASCII.splitlines()]
    assert len(lines) == 31, f'Expected 31 lines (16 horiz + 15 vert), got {len(lines)}'

    links = []
    idx = 0

    def add_box(name, cx, cy, sx, sy, sz, rgba='0.85 0.87 0.90 1'):
        links.append(f"""    <link name="{name}">
      <pose>{cx:.3f} {cy:.3f} {sz / 2:.3f} 0 0 0</pose>
      <collision name="col">
        <geometry><box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box></geometry>
      </collision>
      <visual name="vis">
        <geometry><box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box></geometry>
        <material><ambient>{rgba}</ambient><diffuse>{rgba}</diffuse></material>
      </visual>
    </link>""")

    # Parse horizontal walls (even line indices 0, 2, ..., 30 -> y = 15 down to 0)
    for r in range(16):
        y = 15 - r
        row = lines[r * 2].ljust(61)
        c = 0
        while c < 15:
            if row.startswith('---', c * 4 + 1):
                start = c
                while c < 15 and row.startswith('---', c * 4 + 1):
                    c += 1
                add_box(f'h_{idx}', (start + c) / 2.0, y, (c - start) + WALL_T, WALL_T, WALL_H)
                idx += 1
            else:
                c += 1

    # Parse vertical walls (odd line indices 1, 3, ..., 29 -> y_top = 15 down to 1)
    for c in range(16):
        x = c
        r = 0
        while r < 15:
            row = lines[r * 2 + 1].ljust(61)
            if row[c * 4] == '|':
                start_r = r
                while r < 15 and lines[r * 2 + 1].ljust(61)[c * 4] == '|':
                    r += 1
                y_top, y_bot = 15 - start_r, 15 - r
                add_box(
                    f'v_{idx}', x, (y_top + y_bot) / 2.0, WALL_T, (y_top - y_bot) + WALL_T, WALL_H
                )
                idx += 1
            else:
                r += 1

    # Parse survivor markers (S1..S6) placed in cell interiors
    import re

    for r in range(15):
        row = lines[r * 2 + 1].ljust(61)
        for match in re.finditer(r'S\d+', row):
            cell = match.group(0)
            c = match.start() // 4
            if 0 <= c < 15:
                sx, sy = c + 0.5, (14 - r) + 0.5
                links.append(f"""    <link name="survivor_{cell}">
      <pose>{sx:.2f} {sy:.2f} 0.400 0 0 0</pose>
      <collision name="col">
        <geometry>
          <cylinder><radius>0.18</radius><length>0.80</length></cylinder>
        </geometry>
      </collision>
      <visual name="vis">
        <geometry><cylinder><radius>0.18</radius><length>0.80</length></cylinder></geometry>
        <material><ambient>0.9 0.15 0.15 1</ambient><diffuse>0.9 0.15 0.15 1</diffuse></material>
      </visual>
    </link>""")

    # 2ft x 2ft (0.61m) green launch pad outside bottom-left entrance
    add_box('launch_area', 0.50, -0.50, 0.61, 0.61, 0.01, '0.2 0.8 0.2 1')

    sdf = f"""<?xml version="1.0" ?>
<sdf version="1.7">
  <world name="nidar_airmouse_arena">
    <gravity>0 0 -9.81</gravity>
    <light type="directional" name="sun">
      <cast_shadows>false</cast_shadows>
      <pose>0 0 15 0 0 0</pose>
      <diffuse>0.9 0.9 0.9 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>-0.3 0.3 -0.9</direction>
    </light>
    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry>
            <plane><normal>0 0 1</normal><size>40 40</size></plane>
          </geometry>
        </collision>
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>40 40</size></plane></geometry>
          <material>
            <ambient>0.35 0.35 0.38 1</ambient>
            <diffuse>0.35 0.35 0.38 1</diffuse>
          </material>
        </visual>
      </link>
    </model>
    <model name="nidar_maze">
      <pose>-7.5 -7.5 0 0 0 0</pose>
      <static>true</static>
{chr(10).join(links)}
    </model>
  </world>
</sdf>
"""
    out_path.write_text(sdf)
    print(f'Built {out_path} ({idx} merged wall segments).')


if __name__ == '__main__':
    parse_and_build(Path('src/airmouse_sim/worlds/nidar_airmouse_arena.sdf'))
