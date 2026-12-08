# Dynamic Path Replanning using A*

An interactive Python simulation of an agent navigating a 20 × 20 grid with static walls and a moving obstacle. Originally developed as a Semester 1 academic project and refined for publication.

## Features

- A* search with Manhattan distance and a heap-based priority queue
- Custom start and goal coordinates
- Static walls and a moving obstacle with adjustable velocity
- Event-driven replanning when the remaining route is blocked or unavailable
- Pause, resume, single-step and reset controls
- Agent movement history, step counter and route-change counter

## Run locally

Requires Python 3 and a desktop graphical environment. From the project directory:

```bash
python -m pip install -r requirements.txt
python main.py
```

Enter `0,0` for START and `19,19` for GOAL to try the simulation. Coordinates range from 0 to 19.

## How it works

A* prioritizes cells using `f(n) = g(n) + h(n)`, where `g(n)` is the number of steps travelled and `h(n)` is Manhattan distance to the goal. The obstacle moves first on each simulation tick. If it blocks the remaining route, A* searches again. The agent then advances one cell along an available route. Normal movement does not increase the route-change counter.

## Controls

| Control | Function |
| --- | --- |
| Row velocity | Vertical movement (-1, 0, 1) |
| Column velocity | Horizontal movement (-1, 0, 1) |
| Pause / Resume | Toggle automatic movement |
| Single Step | Advance one simulation tick while paused |
| Reset | Restore the initial state |

## Limitations

This is a discrete educational simulation, not a real robot controller. It reacts to obstacle positions rather than forecasting future trajectories. It uses repeated A* searches, not D* Lite. A retained route may not be the shortest after an obstacle moves away. If no route exists, the agent waits. Replans counts changes to the route, not all search attempts.

## Technologies

Python, Matplotlib, and the standard-library heapq module.

## Future improvements

- Compare A*, BFS and Dijkstra using search time and nodes explored
- Support multiple moving obstacles
- Add automated tests and a visual demo
