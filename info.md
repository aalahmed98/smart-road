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



-----------------------------------------------------------------------------------------------------------------------------------------------------


# Smart Road Traffic Simulation

A sophisticated traffic simulation system that uses multiple algorithms to manage cars at a 4-way intersection with collision avoidance, priority-based yielding, and smooth movement.

## Table of Contents
- [Overview](#overview)
- [Algorithm Components](#algorithm-components)
- [Complete Algorithm Flow](#complete-algorithm-flow)
- [Per-Car Update Process](#per-car-update-process)
- [Key Algorithms Explained](#key-algorithms-explained)

## Overview

This simulation implements a multi-layered hybrid system that combines several algorithms to create realistic and safe traffic behavior at an intersection. The system processes cars in two phases:

1. **Global Phase**: Processes all cars together to detect conflicts and determine priorities
2. **Per-Car Phase**: Updates each car individually using a layered approach

## Algorithm Components

### Core Algorithms

- **SAT (Separating Axis Theorem)**: Detects collisions between rotated rectangles
- **RVO (Reciprocal Velocity Obstacles)**: Smooth avoidance for cars inside intersection
- **DWA (Dynamic Window Approach)**: Optimal speed selection based on multiple criteria
- **Priority System**: Determines which cars should yield based on path type and arrival time
- **Speed Controller**: Gradually adjusts car speeds with acceleration/deceleration limits

## Complete Algorithm Flow

### Phase 1: Global Processing (Once Per Frame)

The following steps execute once per frame, before individual car updates:

#### Step 1: Track Intersection Entry/Exit
- Records when cars enter the intersection (for priority calculation)
- Cleans up state when cars exit (resets yielding, priority boost, etc.)

#### Step 2: Radar Scanning
```rust
radar_system.detect_cars(&cars)
```
- Scans all active cars
- Identifies which cars are currently inside the intersection
- Creates `DetectedCar` objects with position, velocity, direction, and path type

**What it does**: Builds a snapshot of all cars in the intersection for conflict detection.

#### Step 3: SAT Collision Prediction
```rust
radar_system.detect_conflicts(prediction_time)
```
- Uses **Separating Axis Theorem (SAT)** to predict future collisions
- Projects car positions forward by `prediction_time` (default: 1.0 seconds)
- Creates rotated hitboxes for each car (2x width, 2x height inside intersection)
- Tests if projected hitboxes intersect using SAT
- Returns list of conflicting car pairs `(car1_id, car2_id)`

**What SAT does**: Tests if two rotated rectangles overlap by checking if they overlap on all possible separating axes. If any axis shows separation, the rectangles don't intersect.

#### Step 4: Priority System & Conflict Resolution
```rust
resolve_conflicts(conflicts)
```
- Determines which car should yield in each conflict pair
- Priority rules:
  - **Right turns** always have highest priority
  - **First to arrive** gets priority (based on entry time)
  - **Lower numeric priority value** = higher priority
- Sets `is_yielding` flag on lower-priority cars
- Sets `warning_state` (None/Green/Red) based on distance to conflict
- Selects one "active priority car" to proceed through intersection
- Applies 30% speed boost to priority car if path is clear

**What it does**: Decides who goes first when paths conflict, preventing deadlocks.

#### Step 5: Predictive Speed Adjustments
```rust
apply_predictive_speed_adjustments(dt)
```
- Looks 3 seconds ahead to predict conflicts
- **High priority cars**: Speed up to clear intersection faster
- **Low priority cars**: Slow down preemptively to avoid conflicts
- Recursively adjusts until conflicts are resolved or max depth reached

**What it does**: Proactively adjusts speeds to prevent future conflicts before they happen.

#### Step 6: Emergency Conflict Resolution
```rust
detect_and_resolve_emergency_conflicts()
```
- Detects when both cars in a conflict are stopped/braking (deadlock)
- Evaluates each car's "clear path score" (distance to exit, obstacles ahead)
- Selects car with better score to proceed
- Forces selected car to become priority with speed boost
- Forces other car to yield completely

**What it does**: Breaks deadlocks when both cars are stuck waiting for each other.

#### Step 7: Hard Stop Propagation
- Identifies cars that are hard-stopped (yielding with red warning inside intersection)
- Propagates stop to cars behind them in the same lane (queueing behavior)
- Iterates until stable to handle multi-car chains

#### Step 8: Kickstart Stuck Cars
- Detects cars that are stopped for no apparent reason (bug/deadlock)
- Only kicks them if no car is ahead blocking them
- Resumes their movement

#### Step 9: Priority Clearance
- If priority car is blocked by a hard-stopped car in the same lane
- Clears the blocking car to allow priority car to proceed
- Only works for same-lane blocking (not crossing paths)

### Phase 2: Per-Car Update (For Each Car)

After global processing, each car is updated individually using a **5-layer system**:

#### Layer 1: Emergency Braking (Highest Priority)
```rust
car.check_emergency_braking(&all_cars_data)
```
- Checks if time-to-collision (TTC) < 1.0 seconds
- Calculates TTC based on relative velocity and distance
- Considers priority: only brakes if other car has higher priority OR is stopped
- **If triggered**: Car immediately applies emergency brake (stops or slows to 10.0)
- **Special case**: Priority cars can override brake if blocking car is stopped and yielding

**When it runs**: Always checked first, overrides all other behaviors if collision is imminent.

#### Layer 2: Universal Safe Spacing (Outside Intersection Only)
```rust
apply_safe_spacing(car_index, dt, current_count)
```
- Only applies to cars **outside** the intersection
- Maintains safe distance between cars on approach
- Prevents more than 4 cars from entering intersection simultaneously
- Stops cars if intersection capacity is full

**When it runs**: Only for cars approaching the intersection.

#### Layer 3: Warning-Based Yield (Speed Controller)
```rust
speed_controller.update_with_yield(dt, warning_state)
```
- Adjusts speed based on `warning_state` set by priority system:
  - **Red warning**: Stop completely (0.0 speed) - car is yielding in conflict
  - **Green warning**: Slow down (100.0 speed) - approaching conflict zone
  - **None**: Normal speed (v_max = 100.0)
- Uses smooth acceleration/deceleration (not instant)
- **Inside intersection**: Only updates speed, doesn't move (RVO/DWA handles movement)
- **Outside intersection**: Updates speed and moves car

**When it runs**: For all cars, but behavior differs inside vs outside intersection.

#### Layer 4: RVO - Reciprocal Velocity Obstacles (Inside Intersection Only)
```rust
car.calculate_rvo_velocity_simple(dt, &all_cars_data)
car.apply_rvo_velocity(rvo_velocity, dt)
```

**What is RVO?**
RVO (Reciprocal Velocity Obstacles) is an algorithm for smooth collision avoidance. Each car calculates a "preferred velocity" (where it wants to go) and then adjusts it based on nearby cars to avoid collisions.

**How it works**:
1. Calculate preferred velocity (direction to next waypoint × current speed)
2. For each nearby car with higher priority:
   - Calculate avoidance vector (perpendicular direction away from other car)
   - Strength depends on distance and time-to-collision
   - Apply 50% of avoidance to preferred velocity
3. Result is a smooth velocity that avoids collisions while still progressing toward goal
4. Car moves using this RVO-calculated velocity

**When it runs**: Only for cars **inside** the intersection. Outside intersection, cars use simple path following.

#### Layer 5: DWA - Dynamic Window Approach (Inside Intersection Only)
```rust
car.find_best_speed(dt, &all_cars_data)
car.apply_dwa_speed(best_speed, dt)
```

**What is DWA?**
DWA (Dynamic Window Approach) optimizes speed selection by evaluating multiple speed candidates and choosing the best one based on multiple criteria.

**How it works**:
1. **Calculate speed window**: Based on current speed and acceleration limits
   - `v_min = current_speed - max_decel * dt`
   - `v_max = current_speed + max_accel * dt`
2. **Sample speeds**: Tests 5 different speeds within the window
3. **Evaluate each candidate** using weighted scores:
   - **Path score (40%)**: How well speed follows desired path
   - **Obstacle score (40%)**: How safe speed is from nearby obstacles
   - **Speed preference (20%)**: How close speed is to desired speed
4. **Select best**: Chooses speed with highest total score
5. **Apply**: Updates speed controller with chosen speed

**When it runs**: Only for cars **inside** the intersection, after RVO. DWA refines the speed that RVO suggested.

**Note**: Inside intersection, DWA only updates speed - RVO handles the actual movement to avoid double movement.

### Phase 3: Final Processing

#### Collision Detection
```rust
check_all_collisions()
```
- Checks actual collisions between all car pairs
- Uses simple distance check (30px = collision, 60px = near miss)
- Only checks cars inside intersection
- Updates collision/near-miss counters

#### Speed Statistics
- Tracks min/max/average speeds for all active cars
- Used for debugging and performance monitoring

#### Rendering
- Draws all cars with proper rotation
- Shows hitboxes if enabled (H key)
- Displays collision indicators and warning states
- Draws grid overlay if enabled (G key)

## Per-Car Update Process

Here's the exact order of operations for each car every frame:

```
For each active car:
  ├─ If hard-stopped → Stop completely, skip rest
  ├─ If passed intersection → Normal update, skip rest
  │
  ├─ Check entry capacity/rate limiting
  │  └─ If blocked → Stop before intersection
  │
  └─ Multi-Layer System:
     │
     ├─ Layer 1: Emergency Braking?
     │  ├─ If TTC < 1.0s → Apply emergency brake
     │  └─ Skip to next car
     │
     ├─ Layer 2: Safe Spacing? (outside intersection only)
     │  └─ If outside → Apply spacing, move car
     │
     ├─ Layer 3: Warning-Based Yield
     │  ├─ If inside intersection:
     │  │  └─ Update speed only (no movement)
     │  └─ If outside intersection:
     │     └─ Update speed + move car
     │
     ├─ Layer 4: RVO (inside intersection only)
     │  ├─ Calculate RVO velocity
     │  └─ Apply RVO movement
     │
     └─ Layer 5: DWA (inside intersection only)
        ├─ Find best speed
        └─ Apply speed (no movement - RVO handles it)
```

## Key Algorithms Explained

### SAT (Separating Axis Theorem)

**Purpose**: Detect if two rotated rectangles (car hitboxes) intersect.

**How it works**:
1. Get all possible separating axes (2 from each rectangle = 4 total)
2. Project both rectangles onto each axis
3. Check if projections overlap
4. If any axis shows separation → rectangles don't intersect
5. If all axes show overlap → rectangles intersect

**Why it's used**: Cars are rotated rectangles, and we need to predict if their future positions will collide.

### RVO (Reciprocal Velocity Obstacles)

**Purpose**: Smooth collision avoidance that allows multiple cars to navigate around each other.

**Key concepts**:
- **Preferred velocity**: Where the car wants to go (toward next waypoint)
- **Avoidance vector**: Direction to move away from other cars
- **Reciprocal**: Both cars adjust their velocities, sharing the responsibility

**Advantages**:
- Creates natural-looking avoidance behavior
- Works well in crowded intersections
- Smooth transitions (no sudden stops/starts)

### DWA (Dynamic Window Approach)

**Purpose**: Select optimal speed by evaluating multiple candidates.

**Key concepts**:
- **Dynamic window**: Range of achievable speeds based on current speed and acceleration limits
- **Multi-criteria evaluation**: Considers path following, obstacle avoidance, and speed preference
- **Best candidate selection**: Chooses speed that balances all factors

**Advantages**:
- Finds speeds that are both safe and efficient
- Adapts to changing conditions (obstacles, path requirements)
- Works well with RVO for smooth movement

### Priority System

**Purpose**: Determine right-of-way when paths conflict.

**Rules**:
1. Right turns always win
2. First to arrive gets priority (entry time)
3. Lower numeric priority value = higher priority

**Implementation**:
- Calculates priority for each conflict pair
- Sets yielding status on lower-priority car
- Selects one "active priority car" to proceed
- Applies speed boost to priority car

## Intersection Coordinates

The intersection is defined by these boundaries:
- X: 325.0 to 675.0
- Y: 360.0 to 700.0

## Controls

- **Arrow Keys**: Spawn car in that direction (Up/Down/Left/Right)
- **R**: Spawn car in random direction
- **G**: Toggle grid overlay
- **H**: Toggle hitbox visualization
- **ESC**: Exit

## Technical Details

- **Frame rate**: ~60 FPS (16ms per frame)
- **Intersection capacity**: Maximum 4 cars at once
- **Entry rate limit**: 0.05 seconds between cars entering
- **Collision radius**: 30 pixels
- **Near miss radius**: 60 pixels
- **Emergency brake threshold**: TTC < 1.0 seconds
- **Max car speed**: 100.0 pixels/second
- **Max acceleration**: 100.0 pixels/second²
- **Max deceleration**: -1800.0 pixels/second²

## Architecture

The codebase is organized into modules:

- `main.rs`: SDL2 initialization and main game loop
- `car_manager.rs`: Manages all cars, conflict resolution, and update logic
- `car.rs`: Individual car entity with movement, RVO, and DWA
- `radar.rs`: Detects cars in intersection and predicts conflicts
- `collision.rs`: SAT collision detection with hitboxes
- `speed_controller.rs`: Smooth acceleration/deceleration
- `path.rs`: Waypoint-based path following
- `lanes.rs`: Defines all 12 lanes (4 directions × 3 turn types)
- `types.rs`: Core types and constants
- `rendering.rs`: SDL2 rendering functions

