#!/usr/bin/env python3
import random, sys

MAZE_SIZE  = 16
CELL_SIZE  = 0.18
WALL_H     = 0.06    # taller walls so robot laser can detect them
WALL_THICK = 0.012
WALL_COLOR = "0.25 0.25 0.25 1"

def generate_maze(size):
    visited = [[False]*size for _ in range(size)]
    # h_walls[r][c] = horizontal wall on SOUTH side of cell (r,c)
    # v_walls[r][c] = vertical wall on EAST side of cell (r,c)
    h_walls = [[True]*size for _ in range(size)]
    v_walls = [[True]*size for _ in range(size)]

    def carve(r, c):
        visited[r][c] = True
        dirs = [(0,1,'E'),(0,-1,'W'),(1,0,'N'),(-1,0,'S')]
        random.shuffle(dirs)
        for dr, dc, d in dirs:
            nr, nc = r+dr, c+dc
            if 0 <= nr < size and 0 <= nc < size and not visited[nr][nc]:
                if d == 'E':   v_walls[r][c]  = False
                elif d == 'W': v_walls[r][nc] = False
                elif d == 'N': h_walls[r][c]  = False
                elif d == 'S': h_walls[nr][c] = False
                carve(nr, nc)

    carve(0, 0)
    return h_walls, v_walls

def wall_model(name, px, py, pz, sx, sy, sz):
    return f"""
    <model name="{name}">
      <static>true</static>
      <pose>{px:.4f} {py:.4f} {pz:.4f} 0 0 0</pose>
      <link name="link">
        <collision name="col">
          <geometry><box><size>{sx:.4f} {sy:.4f} {sz:.4f}</size></box></geometry>
        </collision>
        <visual name="vis">
          <geometry><box><size>{sx:.4f} {sy:.4f} {sz:.4f}</size></box></geometry>
          <material>
            <ambient>{WALL_COLOR}</ambient>
            <diffuse>{WALL_COLOR}</diffuse>
          </material>
        </visual>
      </link>
    </model>"""

def generate_sdf(seed=42):
    random.seed(seed)
    h_walls, v_walls = generate_maze(MAZE_SIZE)
    W = MAZE_SIZE * CELL_SIZE
    models = []

    # ── Outer boundary (4 thick walls) ──────────────────────────────────
    half = W / 2.0
    th   = WALL_THICK * 2        # boundary is thicker
    # South
    models.append(wall_model("bound_S", half, -th/2,      WALL_H/2, W+th*2, th,     WALL_H))
    # North
    models.append(wall_model("bound_N", half, W+th/2,     WALL_H/2, W+th*2, th,     WALL_H))
    # West
    models.append(wall_model("bound_W", -th/2,    half,   WALL_H/2, th,     W+th*2, WALL_H))
    # East
    models.append(wall_model("bound_E", W+th/2,   half,   WALL_H/2, th,     W+th*2, WALL_H))

    # ── Interior walls ───────────────────────────────────────────────────
    idx = 0
    for r in range(MAZE_SIZE):
        for c in range(MAZE_SIZE):
            cx = c * CELL_SIZE
            cy = r * CELL_SIZE

            # Horizontal wall on NORTH side of cell (r,c) = shared with (r+1,c)
            # Only draw if wall exists and not the outer boundary
            if h_walls[r][c] and r < MAZE_SIZE - 1:
                wx = cx + CELL_SIZE / 2
                wy = cy + CELL_SIZE
                models.append(wall_model(
                    f"hw_{r}_{c}",
                    wx, wy, WALL_H / 2,
                    CELL_SIZE + WALL_THICK, WALL_THICK, WALL_H
                ))
                idx += 1

            # Vertical wall on EAST side of cell (r,c)
            if v_walls[r][c] and c < MAZE_SIZE - 1:
                wx = cx + CELL_SIZE
                wy = cy + CELL_SIZE / 2
                models.append(wall_model(
                    f"vw_{r}_{c}",
                    wx, wy, WALL_H / 2,
                    WALL_THICK, CELL_SIZE + WALL_THICK, WALL_H
                ))
                idx += 1

    # ── Goal marker (flat green platform at center 4 cells) ─────────────
    goal_cx = (7 * CELL_SIZE + 8 * CELL_SIZE + CELL_SIZE) / 2.0
    goal_cy = (7 * CELL_SIZE + 8 * CELL_SIZE + CELL_SIZE) / 2.0
    models.append(f"""
    <model name="goal_marker">
      <static>true</static>
      <pose>{goal_cx:.4f} {goal_cy:.4f} 0.002 0 0 0</pose>
      <link name="link">
        <visual name="vis">
          <geometry><box><size>{2*CELL_SIZE:.4f} {2*CELL_SIZE:.4f} 0.004</size></box></geometry>
          <material>
            <ambient>0.1 0.9 0.1 0.8</ambient>
            <diffuse>0.1 0.9 0.1 0.8</diffuse>
          </material>
        </visual>
      </link>
    </model>""")

    world_body = "\n".join(models)
    return f"""<?xml version="1.0" ?>
<sdf version="1.6">
  <world name="micromouse_maze">
    <gravity>0 0 -9.8</gravity>
    <physics name="default_physics" default="0" type="ode">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1</real_time_factor>
      <real_time_update_rate>1000</real_time_update_rate>
    </physics>
    <include><uri>model://ground_plane</uri></include>
    <include><uri>model://sun</uri></include>
    {world_body}
  </world>
</sdf>"""

if __name__ == '__main__':
    seed = int(sys.argv[1]) if len(sys.argv) > 1 else 42
    print(generate_sdf(seed))
