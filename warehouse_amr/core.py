"""Pure Python planning and motion model; no ROS installation required for tests."""
import heapq
import math
from dataclasses import dataclass
import numpy as np

WIDTH, HEIGHT = 20, 14
RESOLUTION = 1.0  # metres per cell
RADIUS = 0.20
STATIONS = {'HOME': (1, 4), 'A': (1, 12), 'B': (18, 4), 'C': (18, 12)}


def warehouse_grid():
    """Rows are y, columns are x; 100 = occupied, 0 = free."""
    grid = np.zeros((HEIGHT, WIDTH), dtype=np.int8)
    grid[[0, -1], :] = 100
    grid[:, [0, -1]] = 100
    for x in (4, 9, 14):
        for y in (3, 8):
            grid[y:y+3, x:x+2] = 100
    return grid


def cell_center(cell):
    return tuple((c + 0.5) * RESOLUTION for c in cell)


def world_cell(x, y):
    return (math.floor(x / RESOLUTION), math.floor(y / RESOLUTION))


def free(grid, cell):
    x, y = cell
    return 0 <= y < grid.shape[0] and 0 <= x < grid.shape[1] and grid[y, x] == 0


def neighbors(grid, cell):
    x, y = cell
    for nxt in ((x+1,y), (x-1,y), (x,y+1), (x,y-1)):
        if free(grid, nxt):
            yield nxt


def heuristic(a, b):
    return abs(a[0]-b[0]) + abs(a[1]-b[1])


def astar(grid, start, goal):
    """Return cells from start to goal, or [] when no route exists.

    Four-connected grid, unit edge cost, consistent Manhattan heuristic.
    Heap entries are (f, g, cell); stale entries are ignored.
    """
    if not free(grid, start) or not free(grid, goal):
        return []
    frontier = [(heuristic(start, goal), 0, start)]
    costs, parent = {start: 0}, {}
    while frontier:
        _, g, current = heapq.heappop(frontier)
        if g != costs[current]:
            continue
        if current == goal:
            path = [current]
            while current != start:
                current = parent[current]
                path.append(current)
            return path[::-1]
        for nxt in neighbors(grid, current):
            new_g = g + 1
            if new_g < costs.get(nxt, math.inf):
                costs[nxt] = new_g
                parent[nxt] = current
                heapq.heappush(frontier, (new_g + heuristic(nxt, goal), new_g, nxt))
    return []


def wrap_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


@dataclass
class Pose:
    x: float
    y: float
    yaw: float = 0.0


def home_pose():
    return Pose(*cell_center(STATIONS['HOME']))


def collision(grid, x, y, radius=RADIUS):
    """Circle/occupied-cell intersection, including map edges."""
    r = RESOLUTION
    for iy in range(math.floor((y-radius)/r), math.floor((y+radius)/r)+1):
        for ix in range(math.floor((x-radius)/r), math.floor((x+radius)/r)+1):
            if not free(grid, (ix, iy)):
                dx = x - min(max(x, ix*r), (ix+1)*r)
                dy = y - min(max(y, iy*r), (iy+1)*r)
                if dx*dx + dy*dy <= radius*radius:
                    return True
    return False


def integrate(grid, pose, v, w, dt):
    """Unicycle kinematics (equivalent to ideal differential drive).
    Substep the motion to check the circular footprint; reject colliding step.
    Returns (new pose, blocked). No wheel slip or inertia is modelled.
    """
    n = max(1, math.ceil(abs(v)*dt/0.04), math.ceil(abs(w)*dt/0.08))
    h = dt / n
    p = pose
    for _ in range(n):
        mid = p.yaw + w*h/2
        x = p.x + v*math.cos(mid)*h
        y = p.y + v*math.sin(mid)*h
        if collision(grid, x, y):
            return p, True
        p = Pose(x, y, wrap_angle(p.yaw + w*h))
    return p, False


class WaypointFollower:
    """Rotate towards a waypoint, then drive with proportional feedback."""
    def __init__(self):
        self.set_path([])

    def set_path(self, points):
        self.points = list(points)
        self.index = 0

    def command(self, pose):
        """Return linear m/s, angular rad/s, and arrival flag."""
        while self.index < len(self.points):
            x, y = self.points[self.index]
            dx, dy = x-pose.x, y-pose.y
            distance = math.hypot(dx, dy)
            if distance <= 0.045:
                self.index += 1
                continue
            error = wrap_angle(math.atan2(dy, dx) - pose.yaw)
            w = max(-2.0, min(2.0, 3.0*error))
            # Stop forward movement during large heading corrections.
            v = 0.0 if abs(error) > 0.08 else min(1.4, 4.0*distance)
            return v, w, False
        return 0.0, 0.0, bool(self.points)
