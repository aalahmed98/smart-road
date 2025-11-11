## Intersection coordinates :
675.0, 700.0
325.0, 700.0
675.0, 360.0
325.0, 360.0

## algo steps :

- Radar scans intersection for active cars
- SAT algorithm predicts future collisions
- Priority system determines who yields
- Predictive speed adjustments (high priority speeds up, low priority slows down to avoid future conflicts)
- Emergency conflict resolution (resolves deadlocks when both cars are stopped)
- Emergency braking (applies when time-to-collision < 1.0s)
- Speed controller gradually slows yielding cars based on warning state
- RVO (Reciprocal Velocity Obstacles) handles smooth avoidance inside intersection
- DWA (Dynamic Window Approach) optimizes speed selection
- Visual feedback shows car status