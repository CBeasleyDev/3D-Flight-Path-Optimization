# Flight Path Optimizer

A C++ project that models a 3D flight path optimization system. Given a set of waypoints and the connections between them, it finds the lowest-cost route between a starting point and a destination — balancing flight time and fuel use, while respecting no-fly zones.

This project was built from the ground up, layer by layer, starting with basic 3D vector math and building up to a full graph-search implementation. It's a learning project as much as a technical one — every file below was written, tested, and verified against hand-calculated expected values before moving to the next.

## What it does

- Represents real-world geographic waypoints (latitude, longitude, altitude) as points in 3D Cartesian space
- Models the connections between waypoints ("edges") with distance, fuel cost, time cost, and a forbidden flag
- Builds a graph of waypoints and edges
- Runs the A* search algorithm to find the lowest-cost path from a start waypoint to a destination, automatically avoiding any edges marked as forbidden (representing restricted airspace or unsafe routes)
- Adjusts fuel cost estimates based on cruise altitude, reflecting that aircraft burn less fuel at higher altitudes due to reduced aerodynamic drag

## Project structure

| File | Purpose |
|---|---|
| `Vec3.h` | 3D vector math: addition, subtraction, scalar multiply/divide, length, normalization, dot product, cross product, epsilon-based equality |
| `Waypoint.h` | Converts geographic coordinates (lat/lon/altitude) into Cartesian XYZ, and represents a single point along a route |
| `Edge.h` | Represents a flyable connection between two waypoints, computing distance automatically and storing fuel cost, time cost, and a forbidden flag |
| `Graph.h` | Holds a collection of waypoints and edges, with lookup functions (`getEdgesFrom`, `getWayPointId`) that the pathfinder relies on |
| `AStar.h` | The A* search implementation: finds the lowest-cost path through the graph, respecting forbidden edges |
| `Main.cpp` | Test harness — builds sample waypoints/edges/graphs and verifies each layer against hand-calculated expected values |

## Why these design choices

**Real spherical coordinate conversion, not a flat approximation.**
Latitude and longitude don't behave like a flat grid — a degree of longitude represents a very different real-world distance depending on how close you are to the equator versus the poles. Converting to Cartesian XYZ (using standard spherical-to-Cartesian trigonometry) means straight-line vector math — distance, direction — gives physically correct answers everywhere on the globe, not just near the equator.

**A* over plain Dijkstra.**
A* uses a heuristic (straight-line distance to the destination) to prioritize exploring the most promising routes first, rather than expanding outward in every direction equally. Since straight-line distance can never overestimate the true remaining flying distance, it's a safe ("admissible") heuristic — A* is guaranteed to still find the optimal path, just faster than an unguided search.

**A simplified cost model, not full aerodynamic physics.**
Fuel and time cost are estimated using a fixed burn rate and cruise speed, with one altitude-based adjustment (a fuel discount above a cruising altitude threshold, reflecting reduced drag in thinner air). This deliberately stops short of modeling the full standard atmosphere (pressure/temperature/density at altitude) — the goal was to demonstrate the algorithmic core of route optimization without turning the project into an aerospace physics simulation.

**Forbidden zones as a boolean flag on edges**, rather than full geographic polygon geofencing — simpler to implement and test, while still demonstrating that the pathfinder correctly detours around restricted routes instead of ignoring them.

## Example: verifying the pathfinder works

The test harness builds a small "diamond" graph — four waypoints (A, B, C, D) where the direct route A→C→D is shorter than the alternate A→B→D route, but A→C is marked forbidden. Running the pathfinder confirms it correctly returns A→B→D, proving the algorithm actually respects the constraint rather than just finding the shortest raw distance.

## Building and running

Console tests only:

```bash
clang++ -std=c++17 Main.cpp -o Main
./Main
```

Everything, including the 3D visualizer (needs GLFW and GLM: `brew install glfw glm`):

```bash
cmake -S . -B build
cmake --build build
./build/FlightPathTests   # console test harness
./build/FlightPathViz     # OpenGL visualizer
```

## 3D visualizer (OpenGL)

`visualizer/` contains an OpenGL 3.3 renderer (GLFW + bundled GLAD + GLM). It builds a demo network (Atlanta to Charlotte with en-route fixes and one restricted leg), runs `findPath` on it, and animates an aircraft along the result: takeoff roll, liftoff, climb, banked turns through the waypoints, descent, final approach, touchdown and rollout.

- **Green** legs and markers: the route A* chose. **Red dashed**: forbidden edges. **Grey**: unused legs. **Cyan**: airports.
- **Yellow** line and curtain: the smoothed flight trajectory (centripetal Catmull-Rom through the route), with the flown part in white.
- Altitude is drawn 5× exaggerated so cruise altitude is visible over a ~370 km route. Live phase, altitude, speed and heading are shown in the window title.

| Control | Action |
|---|---|
| Left-drag / scroll | Orbit / zoom |
| `C` | Toggle follow camera / overview |
| `Space` | Pause |
| `R` | Restart the flight |
| `+` / `-` | Speed up / slow down |

`FlightPathViz --capture frame.ppm --at-km 3 [--overview]` renders one frame at that point of the flight to an image file and exits.

| File | Purpose |
|---|---|
| `visualizer/Visualizer.cpp` | Demo graph, A* call, window/camera/input, render loop |
| `visualizer/FlightTrajectory.h` | Turns the waypoint route into a smooth trajectory with speed and bank profiles |
| `visualizer/MeshBuilder.h` | GPU mesh wrapper plus procedural airplane and marker geometry |
| `visualizer/Shader.h` | Shader program wrapper |
| `CostModel.h` | Fuel/time estimates, shared by the tests and the visualizer |

## What's next

This project currently runs as a console test harness plus an OpenGL 3D visualizer, with simplified physics. Natural next steps:

- **A GUI layer** — likely Dear ImGui layered on top of the OpenGL render loop, for interactively selecting start/end points and viewing route comparisons
- **More realistic physics** — incorporating the standard atmosphere model (air density as a function of altitude) into the fuel cost calculation, rather than a flat threshold-based discount
- **Learned cost/heuristic functions** — rather than hardcoded formulas, a model trained on real flight data (distance, altitude, aircraft type → actual fuel burned) could provide more realistic edge costs
- **Geographic polygon-based forbidden zones**, replacing the current boolean-flag approach, to support real-world no-fly zone shapes rather than individually flagged edges
