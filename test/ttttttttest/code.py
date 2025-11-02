import pygame
import math
import heapq
import random
import sys

pygame.init()
WIDTH, HEIGHT = 800, 600
WIN = pygame.display.set_mode((WIDTH, HEIGHT))
pygame.display.set_caption("2D Drone: Explore 95% Green then Go to B")

# ======= MAP SETTINGS =======
MAP_IMAGE_PATH = "heatmap2.png"  # <-- replace with your map file
try:
    MAP = pygame.image.load(MAP_IMAGE_PATH).convert()
    MAP = pygame.transform.scale(MAP, (WIDTH, HEIGHT))
except Exception as e:
    print("⚠️ Could not load map image:", e)
    MAP = None

GRID_SIZE = 20
TARGET_GREEN_RATIO = 0.95
SPEED = 3.0  # pixels per frame
FONT = pygame.font.SysFont(None, 20)

PRIORITY_COLORS = {
    'green': ((0, 200, 0), 3),
    'yellow': ((200, 200, 0), 2),
    'red': ((200, 0, 0), 1)
}

# ---------- Color utilities ----------
def color_priority(color):
    r, g, b = color
    best = 0
    for _, (base, p) in PRIORITY_COLORS.items():
        br, bg, bb = base
        dist = abs(r - br) + abs(g - bg) + abs(b - bb)
        if dist < 80:
            best = max(best, p)
    return best


def cell_color_cost(cx, cy, allow_red=True):
    px = cx * GRID_SIZE + GRID_SIZE // 2
    py = cy * GRID_SIZE + GRID_SIZE // 2
    if not MAP:
        return 10
    pr = color_priority(MAP.get_at((px, py))[:3])
    if pr == 3:  # green
        return 1
    elif pr == 2:  # yellow
        return 5
    elif pr == 1:  # red
        if not allow_red:
            return None
        return 500
    return 10


GRID_W, GRID_H = WIDTH // GRID_SIZE, HEIGHT // GRID_SIZE


def in_bounds(nx, ny):
    return 0 <= nx < GRID_W and 0 <= ny < GRID_H


def neighbors(node):
    x, y = node
    for dx, dy in [(1, 0), (-1, 0), (0, 1), (0, -1)]:
        nx, ny = x + dx, y + dy
        if in_bounds(nx, ny):
            yield nx, ny


def manhattan(a, b):
    return abs(a[0] - b[0]) + abs(a[1] - b[1])


# ---------- A* ----------
def a_star_grid(start_px, goal_px, allow_red=False, max_iters=100000):
    sx, sy = int(start_px[0] // GRID_SIZE), int(start_px[1] // GRID_SIZE)
    gx, gy = int(goal_px[0] // GRID_SIZE), int(goal_px[1] // GRID_SIZE)

    start = (sx, sy)
    goal = (gx, gy)
    open_set = [(0, start)]
    came_from = {}
    gscore = {start: 0}
    iters = 0

    while open_set:
        iters += 1
        if iters > max_iters:
            break
        _, current = heapq.heappop(open_set)
        if current == goal:
            path = []
            cur = current
            while cur in came_from:
                cx, cy = cur
                path.append((cx * GRID_SIZE + GRID_SIZE // 2,
                             cy * GRID_SIZE + GRID_SIZE // 2))
                cur = came_from[cur]
            path.append((start[0] * GRID_SIZE + GRID_SIZE // 2,
                         start[1] * GRID_SIZE + GRID_SIZE // 2))
            path.reverse()
            return path

        for nb in neighbors(current):
            cost = cell_color_cost(nb[0], nb[1], allow_red=allow_red)
            if cost is None:
                continue
            tentative = gscore[current] + cost
            if tentative < gscore.get(nb, float('inf')):
                came_from[nb] = current
                gscore[nb] = tentative
                f = tentative + manhattan(nb, goal)
                heapq.heappush(open_set, (f, nb))
    return []


def a_star_try(start_px, goal_px):
    p = a_star_grid(start_px, goal_px, allow_red=False)
    if p:
        return p
    return a_star_grid(start_px, goal_px, allow_red=True)


# ---------- Pre-scan green ----------
green_cells = set()
if MAP:
    for gx in range(GRID_W):
        for gy in range(GRID_H):
            cx = gx * GRID_SIZE + GRID_SIZE // 2
            cy = gy * GRID_SIZE + GRID_SIZE // 2
            if color_priority(MAP.get_at((cx, cy))[:3]) == 3:
                green_cells.add((gx, gy))
TOTAL_GREEN = len(green_cells)

# ---------- State ----------
start = None
goal = None
path = []
phase = "idle"  # idle, explore, to_goal
visited = set()
current_target_cell = None
random_mode = False  # <<< ADDED >>>

clock = pygame.time.Clock()


def grid_from_pos(pos):
    return int(pos[0] // GRID_SIZE), int(pos[1] // GRID_SIZE)


def visited_ratio():
    return 1.0 if TOTAL_GREEN == 0 else len(visited & green_cells) / TOTAL_GREEN


def pick_next_green_target(curr_pos):
    remaining = list(green_cells - visited)
    if not remaining:
        return None
    curr_x, curr_y = curr_pos
    remaining.sort(key=lambda c: math.hypot((c[0]*GRID_SIZE+GRID_SIZE//2)-curr_x,
                                            (c[1]*GRID_SIZE+GRID_SIZE//2)-curr_y))
    for cell in remaining:
        tx = cell[0]*GRID_SIZE + GRID_SIZE//2
        ty = cell[1]*GRID_SIZE + GRID_SIZE//2
        p = a_star_grid(curr_pos, (tx, ty), allow_red=False, max_iters=4000)
        if p:
            return cell
    for cell in remaining:
        tx = cell[0]*GRID_SIZE + GRID_SIZE//2
        ty = cell[1]*GRID_SIZE + GRID_SIZE//2
        p = a_star_grid(curr_pos, (tx, ty), allow_red=True, max_iters=8000)
        if p:
            return cell
    return None


def draw_hud(surface, fps):
    """Draw info text in the upper-left corner."""
    lines = [
        f"FPS: {fps:.1f}",
        f"Phase: {phase}",
        f"Visited green: {len(visited & green_cells)}/{TOTAL_GREEN} ({visited_ratio()*100:.1f}%)",
        f"Drone Speed: {SPEED:.1f}px/frame",
        f"Visited total cells: {len(visited)}",
        f"Remaining green cells: {TOTAL_GREEN - len(visited & green_cells)}",
        f"Random Mode: {'ON' if random_mode else 'OFF'}"  # <<< ADDED >>>
    ]
    y = 8
    for line in lines:
        txt = FONT.render(line, True, (255, 255, 255))
        surface.blit(txt, (8, y))
        y += 18


running = True
while running:
    dt = clock.tick(60) / 1000.0
    fps = clock.get_fps()

    for e in pygame.event.get():
        if e.type == pygame.QUIT:
            running = False
        elif e.type == pygame.MOUSEBUTTONDOWN:
            if e.button == 1:
                start = (float(e.pos[0]), float(e.pos[1]))
                visited.clear()
                path.clear()
                phase = "idle"
                current_target_cell = None
            elif e.button == 3:
                goal = e.pos
                if start:
                    phase = "explore"
                    path.clear()
                    current_target_cell = None
        elif e.type == pygame.KEYDOWN:  # <<< ADDED >>>
            if e.key == pygame.K_i:  # Toggle random placement mode
                random_mode = not random_mode
                print("🔁 Random placement mode:", "ON" if random_mode else "OFF")

    # --- Behavior ---
    if start and goal:
        if phase == "explore":
            if visited_ratio() >= TARGET_GREEN_RATIO:
                phase = "to_goal"
                path = a_star_try(start, goal)
                current_target_cell = None
            else:
                if not path:
                    next_cell = pick_next_green_target(start)
                    if next_cell is None:
                        phase = "to_goal"
                        path = a_star_try(start, goal)
                        current_target_cell = None
                    else:
                        current_target_cell = next_cell
                        tx = next_cell[0]*GRID_SIZE + GRID_SIZE//2
                        ty = next_cell[1]*GRID_SIZE + GRID_SIZE//2
                        path = a_star_try(start, (tx, ty))
                        if not path:
                            visited.add(next_cell)
                            current_target_cell = None
        elif phase == "to_goal" and not path:
            # Mission complete
            if random_mode:  # <<< ADDED >>>
                # Choose new random goal and restart mission
                goal = (random.randint(0, WIDTH-1), random.randint(0, HEIGHT-1))
                visited.clear()
                phase = "explore"
                path.clear()
                current_target_cell = None
                print("🎯 New random goal:", goal)
            else:
                path = a_star_try(start, goal)

    # --- Movement ---
    if path and start:
        target_px = path[0]
        sx, sy = start
        tx, ty = target_px
        dist = math.hypot(tx - sx, ty - sy)
        if dist < SPEED or dist == 0:
            start = (tx, ty)
            path.pop(0)
        else:
            ang = math.atan2(ty - sy, tx - sx)
            start = (sx + SPEED * math.cos(ang), sy + SPEED * math.sin(ang))
        visited.add(grid_from_pos(start))

    # --- Drawing ---
    WIN.blit(MAP, (0, 0)) if MAP else WIN.fill((40, 40, 40))

    if path and start:
        pts = [(int(start[0]), int(start[1]))] + [(int(px), int(py)) for px, py in path]
        if len(pts) > 1:
            pygame.draw.lines(WIN, (0, 200, 255), False, pts, 3)

    for (gx, gy) in visited:
        cx, cy = gx * GRID_SIZE, gy * GRID_SIZE
        s = pygame.Surface((GRID_SIZE, GRID_SIZE), pygame.SRCALPHA)
        s.fill((0, 255, 0, 50))
        WIN.blit(s, (cx, cy))

    if start:
        pygame.draw.circle(WIN, (0, 255, 255), (int(start[0]), int(start[1])), 6)
    if goal:
        pygame.draw.circle(WIN, (255, 255, 255), (int(goal[0]), int(goal[1])), 8)
    if current_target_cell:
        tx = current_target_cell[0]*GRID_SIZE + GRID_SIZE//2
        ty = current_target_cell[1]*GRID_SIZE + GRID_SIZE//2
        pygame.draw.circle(WIN, (255, 200, 0), (tx, ty), 6, 2)

    draw_hud(WIN, fps)
    pygame.display.flip()

pygame.quit()
sys.exit()
