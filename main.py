import heapq
import matplotlib.pyplot as plt
import matplotlib.animation as animation
from matplotlib.widgets import Button, Slider

# ==========================================
# 1. GRID AND USER INPUT
# ==========================================

SIZE = 20

def get_coordinate(message):
    while True:
        try:
            r, c = map(int, input(message).split(","))
            if 0 <= r < SIZE and 0 <= c < SIZE:
                return (r, c)
            print("Coordinates must be between 0 and 19.")
        except ValueError:
            print("Enter like this: 0,0")

print("\nDYNAMIC PATH REPLANNING USING A*")
START = get_coordinate("Enter START (row,column): ")
GOAL = get_coordinate("Enter GOAL (row,column): ")

if START == GOAL:
    raise ValueError("START and GOAL must be different.")

# ==========================================
# 2. FIXED WALLS
# ==========================================

STATIC_OBSTACLES = set()

for col in [4, 9, 14]:
    for row in range(SIZE):
        if row not in [3, 10, 16]:
            STATIC_OBSTACLES.add((row, col))

wall_sections = [
    (5, 1, 4), (5, 6, 9), (5, 11, 14), (5, 16, 19),
    (13, 0, 3), (13, 5, 8), (13, 10, 13), (13, 15, 18),
    (2, 11, 13), (7, 1, 3), (8, 16, 18),
    (17, 6, 8)
]

for row, start_col, end_col in wall_sections:
    for col in range(start_col, end_col + 1):
        STATIC_OBSTACLES.add((row, col))

STATIC_OBSTACLES.discard(START)
STATIC_OBSTACLES.discard(GOAL)

# ==========================================
# 3. DYNAMIC OBSTACLE
# ==========================================

obstacle = (10, 10)

if obstacle in STATIC_OBSTACLES or obstacle in [START, GOAL]:
    obstacle = next(
        (r, c)
        for r in range(SIZE)
        for c in range(SIZE)
        if (r, c) not in STATIC_OBSTACLES
        and (r, c) not in [START, GOAL]
    )

initial_obstacle = obstacle

# Velocity values controlled by sliders
row_velocity = 0
col_velocity = 1

# ==========================================
# 4. A* PATHFINDING
# ==========================================

def heuristic(a, b):
    return abs(a[0] - b[0]) + abs(a[1] - b[1])


def get_neighbors(pos):
    r, c = pos

    candidates = [
        (r-1, c), (r+1, c),
        (r, c-1), (r, c+1)
    ]

    return [
        p for p in candidates
        if 0 <= p[0] < SIZE and 0 <= p[1] < SIZE
    ]


def astar(start, goal, blocked):
    queue = [(heuristic(start, goal), start)]
    came_from = {}
    cost = {start: 0}

    while queue:
        _, current = heapq.heappop(queue)

        if current == goal:
            result = [current]
            while current in came_from:
                current = came_from[current]
                result.append(current)
            return result[::-1]

        for nxt in get_neighbors(current):
            if nxt in blocked:
                continue

            new_cost = cost[current] + 1

            if nxt not in cost or new_cost < cost[nxt]:
                cost[nxt] = new_cost
                priority = new_cost + heuristic(nxt, goal)
                heapq.heappush(queue, (priority, nxt))
                came_from[nxt] = current

    return []


# ==========================================
# 5. SIMULATION VARIABLES
# ==========================================

agent = START
agent_history = [START]
path = []

paused = False
total_steps = 0
replanning_count = 0


def replan(count=True):
    global path, replanning_count

    old_path = path.copy()

    blocked = STATIC_OBSTACLES | {obstacle}
    path = astar(agent, GOAL, blocked)

    if count and path != old_path:
        replanning_count += 1


replan(count=False)

if not path:
    print("No initial path. The agent will wait for an available route.")


# ==========================================
# 6. MOVE OBSTACLE USING VELOCITY
# ==========================================

def move_obstacle():
    global obstacle, row_velocity, col_velocity

    # Try the current velocity first.
    # If blocked, reverse one or both directions.
    velocity_options = [
        (row_velocity, col_velocity),
        (-row_velocity, col_velocity),
        (row_velocity, -col_velocity),
        (-row_velocity, -col_velocity)
    ]

    tried = set()

    for rv, cv in velocity_options:
        if (rv, cv) in tried:
            continue
        tried.add((rv, cv))

        candidate = (
            obstacle[0] + rv,
            obstacle[1] + cv
        )

        if (
            0 <= candidate[0] < SIZE
            and 0 <= candidate[1] < SIZE
            and candidate not in STATIC_OBSTACLES
            and candidate not in [agent, START, GOAL]
        ):
            obstacle = candidate
            row_velocity = rv
            col_velocity = cv

            # Update sliders to show the actual direction
            row_slider.set_val(rv)
            col_slider.set_val(cv)
            return

    # No valid movement is possible
    # Obstacle stays where it is.


# ==========================================
# 7. SIMULATION STEP
# ==========================================

def simulation_step():
    global agent, total_steps

    if agent == GOAL:
        return

    # First move the obstacle
    move_obstacle()

    # Replan only if the remaining route is blocked or missing.
    if not path or obstacle in path:
        replan()

    # Move agent along the new path
    if path and len(path) > 1:
        next_position = path[1]

        if (
            next_position not in STATIC_OBSTACLES
            and next_position != obstacle
        ):
            agent = next_position
            agent_history.append(agent)
            total_steps += 1

            # Keep the remaining route without counting normal movement.
            path.pop(0)

    if agent == GOAL:
        if not paused:
            pause_resume(None)
    draw()


def update(frame):
    if not paused:
        simulation_step()


# ==========================================
# 8. DRAW GRID
# ==========================================

fig, ax = plt.subplots(figsize=(11, 9))
plt.subplots_adjust(bottom=0.34, right=0.82)


def draw():
    ax.clear()

    ax.set_xlim(-0.5, SIZE - 0.5)
    ax.set_ylim(SIZE - 0.5, -0.5)
    ax.set_xticks(range(SIZE))
    ax.set_yticks(range(SIZE))
    ax.grid(True, color="lightgray")

    # Fixed walls
    if STATIC_OBSTACLES:
        ax.scatter(
            [p[1] for p in STATIC_OBSTACLES],
            [p[0] for p in STATIC_OBSTACLES],
            color="black", marker="s", s=160,
            label="Fixed Walls"
        )

    # Planned path
    if path:
        ax.plot(
            [p[1] for p in path],
            [p[0] for p in path],
            color="blue", linewidth=3,
            label="Replanned Path"
        )

    # Agent history
    ax.plot(
        [p[1] for p in agent_history],
        [p[0] for p in agent_history],
        color="green", linewidth=2,
        alpha=0.6, label="Agent History"
    )

    # Moving obstacle
    ax.scatter(
        obstacle[1], obstacle[0],
        color="red", marker="s", s=240,
        label="Moving Obstacle"
    )

    # Agent
    ax.scatter(
        agent[1], agent[0],
        color="lime", edgecolors="black",
        s=200, label="Agent"
    )

    # Start and goal
    ax.scatter(
        START[1], START[0],
        color="cyan", s=140, label="START"
    )

    ax.scatter(
        GOAL[1], GOAL[0],
        color="orange", marker="*",
        s=250, label="GOAL"
    )

    status = "Goal reached" if agent == GOAL else ("Waiting for a path" if not path else "Route available")
    ax.set_aspect("equal")
    ax.set_title(
        "Dynamic Path Replanning using A*\n"
        f"Steps: {total_steps} | Replans: {replanning_count} | "
        f"Velocity: ({row_velocity}, {col_velocity}) | {status}",
        fontsize=12
    )

    ax.legend(loc="upper left", bbox_to_anchor=(1.01, 1))
    fig.canvas.draw_idle()


# ==========================================
# 9. VELOCITY SLIDERS
# ==========================================

ax_row = plt.axes([0.20, 0.25, 0.55, 0.025])
ax_col = plt.axes([0.20, 0.20, 0.55, 0.025])

row_slider = Slider(
    ax_row,
    "Row Velocity",
    -1, 1,
    valinit=row_velocity,
    valstep=1
)

col_slider = Slider(
    ax_col,
    "Column Velocity",
    -1, 1,
    valinit=col_velocity,
    valstep=1
)


def change_row_velocity(value):
    global row_velocity
    row_velocity = int(value)


def change_col_velocity(value):
    global col_velocity
    col_velocity = int(value)


row_slider.on_changed(change_row_velocity)
col_slider.on_changed(change_col_velocity)


# ==========================================
# 10. BUTTONS
# ==========================================

def pause_resume(event):
    global paused
    paused = not paused
    pause_button.label.set_text("Resume" if paused else "Pause")


def single_step(event):
    global paused
    paused = True
    pause_button.label.set_text("Resume")
    simulation_step()


def reset_simulation(event):
    global agent, obstacle, row_velocity, col_velocity
    global path, agent_history, total_steps
    global replanning_count, paused

    agent = START
    obstacle = initial_obstacle
    row_velocity = 0
    col_velocity = 1

    row_slider.set_val(row_velocity)
    col_slider.set_val(col_velocity)

    agent_history = [START]
    total_steps = 0
    replanning_count = 0
    paused = False

    pause_button.label.set_text("Pause")
    replan(count=False)
    draw()


ax_pause = plt.axes([0.20, 0.08, 0.15, 0.06])
ax_step = plt.axes([0.38, 0.08, 0.15, 0.06])
ax_reset = plt.axes([0.56, 0.08, 0.15, 0.06])

pause_button = Button(ax_pause, "Pause")
step_button = Button(ax_step, "Single Step")
reset_button = Button(ax_reset, "Reset")

pause_button.on_clicked(pause_resume)
step_button.on_clicked(single_step)
reset_button.on_clicked(reset_simulation)


# ==========================================
# 11. RUN SIMULATION
# ==========================================

draw()

ani = animation.FuncAnimation(
    fig,
    update,
    interval=450,
    cache_frame_data=False
)

plt.show()