import math
from collections import deque

UNKNOWN = 0
OPEN = 1
WALL = 2
VISITED = 3

class Mapping:
    SYMBOLS = {
        UNKNOWN: "?",
        OPEN: ".",
        WALL: "#",
        VISITED: "V"
    }

    def __init__(self, map_size=16, wall_thresh_go=0.11):
        self.map_size = map_size
        self.map = [[UNKNOWN for _ in range(map_size)] for _ in range(map_size)]
        self.cost_map = [[-1 for _ in range(map_size)] for _ in range(map_size)]  # -1 = unreachable

        # Retained for legacy use if other code references it
        self.wall_thresh_go = wall_thresh_go

        # Hysteresis thresholds
        self.wall_close = 0.18
        self.wall_open  = 0.21

    def get_direction(self, yaw_rad):
        yaw = math.atan2(math.sin(yaw_rad), math.cos(yaw_rad))
        deg = math.degrees(yaw)
        if deg < 0:
            deg += 360

        # Match to: North=+90°, East=0°, South=270°, West=180°
        if 45 <= deg < 135:
            return 0  # North
        elif deg >= 315 or deg < 45:
            return 1  # East
        elif 225 <= deg < 315:
            return 2  # South
        else:
            return 3  # West


    def neighbor_offsets_by_dir(self, dir_idx):
        if dir_idx == 0:       # North
            return {"front": (0, 1),  "left": (-1, 0), "right": (1, 0)}
        elif dir_idx == 1:     # East
            return {"front": (1, 0),  "left": (0, 1),  "right": (0, -1)}
        elif dir_idx == 2:     # South
            return {"front": (0, -1), "left": (1, 0),  "right": (-1, 0)}
        else:                  # West
            return {"front": (-1, 0), "left": (0, -1), "right": (0, 1)}

    def apply_hysteresis(self, current_val, measured_dist):
        # Only change UNKNOWN based on two thresholds; keep confirmed states as-is
        if current_val == UNKNOWN:
            if measured_dist < self.wall_close:
                return WALL
            elif measured_dist > self.wall_open:
                return OPEN
            else:
                return UNKNOWN
        else:
            return current_val

    def update_map(self, cell_x, cell_y, front, left, right, current_yaw):
        print(f"[MAPPING] Updating cell ({cell_x}, {cell_y}) | Yaw: {current_yaw:.2f} rad")

        if not (0 <= cell_x < self.map_size and 0 <= cell_y < self.map_size):
            print("    Current cell out of bounds, skipping update.")
            return

        # Mark current as visited
        self.map[cell_y][cell_x] = VISITED

        # Discretize heading and get fixed neighbor offsets
        dir_idx = self.get_direction(current_yaw)
        offsets = self.neighbor_offsets_by_dir(dir_idx)  # FIX: name 'offsets' (not 'offset')

        readings = [("front", front), ("left", left), ("right", right)]

        for name, dist in readings:
            dx, dy = offsets[name]
            # FIX: neighbor indices must be (x+dx, y+dy), not (y+dx, y+dy)
            nx = cell_x + dx
            ny = cell_y + dy

            print(f"    {name.upper()} target cell: ({nx}, {ny}) | dist={dist:.2f}")

            if 0 <= nx < self.map_size and 0 <= ny < self.map_size:
                old_val = self.map[ny][nx]
                new_val = self.apply_hysteresis(old_val, dist)

                if new_val != old_val:
                    self.map[ny][nx] = new_val
                    print(f"      → {self.SYMBOLS[new_val]} set at ({nx}, {ny}) [from {self.SYMBOLS[old_val]}]")
                else:
                    print(f"      → no change ({self.SYMBOLS[old_val]})")
            else:
                print("      → out of bounds, skipped")

        # Recalculate flood fill (consider moving this to trigger only on new-cell entry)
        self.run_flood_fill(goal_x=15, goal_y=15)

        print(f"[MAPPING] Map updated. Total visited cells: {sum(row.count(VISITED) for row in self.map)}")
        self.print_map()
        self.print_cost_map()
        print("\n" + "-"*40 + "\n")

    def run_flood_fill(self, goal_x, goal_y):
        """Compute flood fill distances from the goal, allowing unknown cells."""
        # Reset cost map
        self.cost_map = [[-1 for _ in range(self.map_size)] for _ in range(self.map_size)]

        # FIX: bounds check for goal
        if not (0 <= goal_x < self.map_size and 0 <= goal_y < self.map_size):
            print("[FLOOD FILL] Goal out of bounds! Aborting flood fill.")
            return

        if self.map[goal_y][goal_x] == WALL:
            print("[FLOOD FILL] Goal is a wall! Aborting flood fill.")
            return

        q = deque()
        q.append((goal_x, goal_y))
        self.cost_map[goal_y][goal_x] = 0

        while q:
            x, y = q.popleft()
            current_cost = self.cost_map[y][x]

            for dx, dy in [(0, 1), (1, 0), (0, -1), (-1, 0)]:  # 4-connected
                nx, ny = x + dx, y + dy
                if 0 <= nx < self.map_size and 0 <= ny < self.map_size:
                    # Treat UNKNOWN as traversable in exploration; block only explicit WALL
                    if self.map[ny][nx] != WALL and self.cost_map[ny][nx] == -1:
                        self.cost_map[ny][nx] = current_cost + 1
                        q.append((nx, ny))

    def print_map(self):
        print("[MAP STATE]")
        for row in reversed(self.map):
            print(" ".join(self.SYMBOLS[cell] for cell in row))

    def print_cost_map(self):
        print("[COST MAP]")
        for row in reversed(self.cost_map):
            print(" ".join(f"{cell:2}" if cell != -1 else "##" for cell in row))
