# Autonomous Robotics Digital Twin Platform (ARDTP)

A real-time 2D robotics simulation built in C++ with SFML, demonstrating autonomous navigation, sensor-based perception, state machine control, and digital twin metrics collection.

## Demo

- Robot navigates dynamic environments using A* path planning
- 16-ray LiDAR sensor array with Gaussian noise detects obstacles in real time
- 5-state finite state machine controls robot behaviour
- PID controller provides smooth heading control
- Dynamic moving obstacles trigger sensor-based avoidance and replanning
- Metrics dashboard tracks success rate, path efficiency, collision count, and time to target
- CSV reports generated automatically after each simulation session

## Skills Demonstrated

- **C++ / OOP** — modular architecture across 15+ classes
- **Path Planning** — A* with 8-directional movement and diagonal corner avoidance
- **Control Systems** — PID heading controller with anti-windup and derivative damping
- **Sensor Modeling** — ray casting with Gaussian noise simulation
- **State Machines** — polymorphic FSM with 5 states and clean transition logic
- **Digital Twin** — automated metrics collection and CSV telemetry logging
- **Systems Engineering** — layered architecture separating perception, planning, control, and rendering

## Build Instructions

### Prerequisites
- macOS with Homebrew
- CMake 3.16+
- SFML 3.0.2

```bash
brew install cmake sfml
```

### Build

```bash
git clone https://github.com/ananyachandra316/ardtp.git
cd ardtp
mkdir build && cd build
cmake ..
make
./ardtp
```

## Controls

| Input | Action |
|-------|--------|
| Left click | Place / remove obstacle |
| Right click (two-finger tap) | Set navigation goal |
| Escape | Quit |

## Project Structure
ardtp/

├── include/

│   ├── core/          # World, occupancy grid, dynamic obstacles

│   ├── robot/         # Robot entity, pose, PID controller

│   ├── perception/    # Ray caster, sensor array, sensor readings

│   ├── planning/      # A* planner, waypoints

│   ├── control/       # PID controller

│   ├── statemachine/  # FSM states and robot brain

│   ├── twin/          # Metrics collector, telemetry logger

│   └── rendering/     # Debug HUD

├── src/               # Implementation files

├── assets/fonts/      # UI font

├── config/            # Simulation parameters

└── output/reports/    # Generated CSV reports

## Architecture

The project follows a strict layered architecture:
Rendering & UI

↑

Simulation Core (World, OccupancyGrid)

↑

Perception | Planning | Control

↑

Robot Entity & State Machine

↑

Digital Twin & Metrics Engine

↑

CSV Reports & Debug Dashboard

Each layer communicates through well-defined interfaces. The renderer never touches the planner. The state machine never calls SFML. This mirrors real robotics system architecture (ROS2 node separation).

## Simulation Metrics

After each session, a CSV report is saved to `output/reports/simulation_report.csv` containing:

| Metric | Description |
|--------|-------------|
| success | Did the robot reach the goal? |
| collision_count | Number of obstacle avoidance events |
| path_length | Total distance travelled in pixels |
| path_efficiency | Straight-line distance / path length |
| time_to_target | Seconds to reach goal |

## Phase Breakdown

| Phase | Features |
|-------|----------|
| 1 | SFML window, occupancy grid, A* path planning, robot movement |
| 2 | LiDAR sensor array, Gaussian noise, 5-state FSM |
| 3 | PID heading control, dynamic obstacles, sensor avoidance |
| 4 | Metrics collection, CSV reporting, debug HUD |