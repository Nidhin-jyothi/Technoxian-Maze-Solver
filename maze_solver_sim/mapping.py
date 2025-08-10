import math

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

    def __init__(self, map_size=16, wall_thresh_go=0.30):
        self.map_size = map_size
        self.map = [[UNKNOWN for _ in range(2*map_size)] for _ in range(map_size)]
        self.wall_thresh_go = wall_thresh_go

    def update_map(self, cell_x, cell_y, front, left, right, current_yaw):
        print(f"[MAPPING] Updating cell ({cell_x}, {cell_y}) | Yaw: {current_yaw:.2f} rad")
        self.map[cell_y][cell_x] = VISITED

        directions = [
            ("front", front, 0),
            ("left", left, math.pi/2),
            ("right", right, -math.pi/2)
        ]

        for name, dist, offset in directions:
            # Swap sin/cos to match Gazebo's +Y forward convention
            nx = cell_x + round(math.sin(current_yaw + offset))
            ny = cell_y + round(math.cos(current_yaw + offset))
            
            print(f"    {name.upper()} target cell: ({nx}, {ny}) | dist={dist:.2f}")
            
            if 0 <= nx < self.map_size and 0 <= ny < self.map_size:
                if dist < self.wall_thresh_go:
                    self.map[ny][nx] = WALL
                    print(f"      → WALL set at ({nx}, {ny})")
                elif self.map[ny][nx] == UNKNOWN:
                    self.map[ny][nx] = OPEN
                    print(f"      → OPEN set at ({nx}, {ny})")
                else:
                    print(f"      → already known as {self.SYMBOLS[self.map[ny][nx]]}")

        print(f"[MAPPING] Map updated. Total visited cells: {sum(row.count(VISITED) for row in self.map)}")
        self.print_map()
        print("\n" + "-"*40 + "\n")

    def print_map(self):
        for row in reversed(self.map):  # reversed so y=0 is bottom
            print(" ".join(self.SYMBOLS[cell] for cell in row))

    def look_ahead(self, cell_x, cell_y, angle):
        nx = cell_x + round(math.sin(angle))
        ny = cell_y + round(math.cos(angle))
        if 0 <= nx < self.map_size and 0 <= ny < self.map_size:
            return self.map[ny][nx]
        return WALL
