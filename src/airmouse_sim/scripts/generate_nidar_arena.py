#!/usr/bin/env python3
"""
Generates the NIDAR AirMouse Annexure 5 Reference Arena (15m x 15m)
as a Gazebo SDF world file (compatible with both gz sim and Gazebo Classic).
"""

WALL_HEIGHT = 2.4384  # 8 feet in meters
WALL_THICKNESS = 0.08 # 8 cm partition thickness

# Horizontal walls: (y, x_start, x_end) in meters
HORIZONTAL_WALLS = [
    # Outer boundary (bottom wall leaves x=0..1 open for Entry/Exit)
    (15, 0, 15),
    (0, 1, 15),
    # Internal horizontal segments (top to bottom)
    (14, 3, 9), (14, 12, 13),
    (13, 1, 5), (13, 8, 11), (13, 13, 15),
    (12, 2, 7), (12, 9, 13),
    (11, 0, 4), (11, 6, 12), (11, 13, 15),
    (10, 1, 3), (10, 4, 6), (10, 7, 9), (10, 11, 12),
    (9, 3, 4), (9, 7, 9), (9, 12, 13), (9, 14, 15),
    (8, 2, 4), (8, 6, 7), (8, 9, 10), (8, 13, 15),
    (7, 0, 2), (7, 4, 6), (7, 7, 9), (7, 10, 13),
    (6, 1, 3), (6, 5, 8), (6, 9, 12), (6, 14, 15),
    (5, 0, 1), (5, 3, 5), (5, 6, 10), (5, 11, 14),
    (4, 2, 4), (4, 6, 8), (4, 9, 10), (4, 11, 13),
    (3, 1, 2), (3, 4, 5), (3, 6, 8), (3, 10, 11), (3, 13, 14),
    (2, 3, 6), (2, 8, 9), (2, 11, 12),
    (1, 1, 2), (1, 3, 6), (1, 7, 8), (1, 9, 11), (1, 12, 13),
]

# Vertical walls: (x, y_start, y_end) in meters
VERTICAL_WALLS = [
    # Outer left and right boundaries
    (0, 0, 15),
    (15, 0, 15),
    # Internal vertical segments (left to right)
    (1, 0, 1), (1, 2, 4), (1, 6, 7), (1, 8, 10), (1, 13, 14),
    (2, 1, 3), (2, 4, 6), (2, 7, 8), (2, 11, 12),
    (3, 2, 3), (3, 5, 7), (3, 8, 9), (3, 14, 15),
    (4, 3, 4), (4, 6, 8), (4, 9, 11), (4, 12, 13),
    (5, 2, 3), (5, 4, 5), (5, 7, 9), (5, 10, 11),
    (6, 1, 3), (6, 4, 6), (6, 8, 10), (6, 12, 14),
    (7, 4, 5), (7, 7, 9), (7, 10, 12),
    (8, 2, 3), (8, 5, 7), (8, 9, 11), (8, 13, 14),
    (9, 0, 2), (9, 3, 5), (9, 8, 9), (9, 11, 12),
    (10, 2, 4), (10, 6, 8), (10, 9, 11), (10, 12, 13),
    (11, 2, 4), (11, 4, 6), (11, 7, 9), (11, 10, 12), (11, 13, 14),
    (12, 1, 2), (12, 6, 7), (12, 9, 11), (12, 14, 15),
    (13, 0, 3), (13, 5, 8), (13, 9, 11), (13, 11, 13), (13, 14, 15),
    (14, 1, 3), (14, 4, 6), (14, 7, 9), (14, 12, 13),
]

# Survivor locations: (name, x, y) inside their 2m x 2m rooms
SURVIVORS = [
    ("S1", 2.5, 2.5),
    ("S2", 6.5, 1.5),
    ("S3", 11.5, 2.5),
    ("S4", 2.5, 9.5),
    ("S5", 7.5, 8.5),
    ("S6", 13.5, 9.5),
]

def make_wall_link(name, cx, cy, sx, sy):
    return f"""    <link name="{name}">
      <pose>{cx:.3f} {cy:.3f} {WALL_HEIGHT / 2:.3f} 0 0 0</pose>
      <collision name="col">
        <geometry><box><size>{sx:.3f} {sy:.3f} {WALL_HEIGHT:.3f}</size></box></geometry>
      </collision>
      <visual name="vis">
        <geometry><box><size>{sx:.3f} {sy:.3f} {WALL_HEIGHT:.3f}</size></box></geometry>
        <material>
          <ambient>0.85 0.87 0.90 1</ambient>
          <diffuse>0.85 0.87 0.90 1</diffuse>
        </material>
      </visual>
    </link>"""

def build_sdf():
    links = []
    idx = 0

    for y, x1, x2 in HORIZONTAL_WALLS:
        length = abs(x2 - x1) + WALL_THICKNESS
        cx = (x1 + x2) / 2.0
        links.append(make_wall_link(f"h_wall_{idx}", cx, y, length, WALL_THICKNESS))
        idx += 1

    for x, y1, y2 in VERTICAL_WALLS:
        length = abs(y2 - y1) + WALL_THICKNESS
        cy = (y1 + y2) / 2.0
        links.append(make_wall_link(f"v_wall_{idx}", x, cy, WALL_THICKNESS, length))
        idx += 1

    # 2ft x 2ft (0.6096m) Launch Area outside (x=0..1, y=0)
    links.append("""    <link name="launch_area">
      <pose>0.500 -0.500 0.005 0 0 0</pose>
      <visual name="vis">
        <geometry><box><size>0.610 0.610 0.010</size></box></geometry>
        <material>
          <ambient>0.2 0.8 0.2 1</ambient>
          <diffuse>0.2 0.8 0.2 1</diffuse>
        </material>
      </visual>
    </link>""")

    # Survivor markers (cylinders representing human/dummy targets)
    for name, sx, sy in SURVIVORS:
        links.append(f"""    <link name="survivor_{name}">
      <pose>{sx:.2f} {sy:.2f} 0.400 0 0 0</pose>
      <collision name="col">
        <geometry><cylinder><radius>0.18</radius><length>0.80</length></cylinder></geometry>
      </collision>
      <visual name="vis">
        <geometry><cylinder><radius>0.18</radius><length>0.80</length></cylinder></geometry>
        <material>
          <ambient>0.9 0.15 0.15 1</ambient>
          <diffuse>0.9 0.15 0.15 1</diffuse>
        </material>
      </visual>
    </link>""")

    sdf = f"""<?xml version="1.0" ?>
<sdf version="1.7">
  <world name="nidar_airmouse_arena">
    <gravity>0 0 -9.81</gravity>
    <light type="directional" name="sun">
      <cast_shadows>false</cast_shadows>
      <pose>7.5 7.5 15 0 0 0</pose>
      <diffuse>0.9 0.9 0.9 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>-0.3 0.3 -0.9</direction>
    </light>

    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>40 40</size></plane></geometry>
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
    with open("nidar_airmouse_arena.sdf", "w") as f:
        f.write(sdf)
    print("Generated nidar_airmouse_arena.sdf successfully.")

if __name__ == "__main__":
    build_sdf()
