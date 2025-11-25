# Smart Road Traffic Simulation - Complete Project Explanation

## 📋 Table of Contents
1. [Project Overview](#project-overview)
2. [Folder Structure](#folder-structure)
3. [File-by-File Explanation](#file-by-file-explanation)
4. [Algorithm Flow](#algorithm-flow)
5. [Key Algorithms Explained](#key-algorithms-explained)
6. [Data Flow](#data-flow)

---

## 🎯 Project Overview

**What it does:**
This is a sophisticated 4-way intersection traffic simulation system written in Rust. It simulates multiple cars navigating through an intersection with:
- **Collision avoidance** using multiple algorithms
- **Priority-based yielding** (right turns have priority, first-come-first-served)
- **Smooth movement** with acceleration/deceleration
- **Real-time conflict detection** and resolution
- **Visual feedback** showing car states, hitboxes, and statistics

**Key Features:**
- Maximum 4 cars in intersection at once
- Entry rate limiting (0.05 seconds between entries)
- Emergency braking when collision is imminent
- Deadlock detection and resolution
- Multi-layer algorithm system (Emergency Brake → Safe Spacing → Warning Yield → RVO → DWA)

---

## 📁 Folder Structure

```
smart-road/
├── src/                    # Source code
│   ├── main.rs            # Entry point, SDL2 initialization, game loop
│   ├── lib.rs             # Library module declarations
│   ├── types.rs           # Core types, enums, constants
│   ├── car.rs             # Individual car entity and behavior
│   ├── car_manager.rs     # Manages all cars, conflict resolution
│   ├── radar.rs           # Detects cars in intersection, predicts conflicts
│   ├── collision.rs       # SAT collision detection with hitboxes
│   ├── speed_controller.rs # Smooth acceleration/deceleration
│   ├── path.rs            # Waypoint-based path following
│   ├── lanes.rs           # Defines 12 lanes (4 directions × 3 turn types)
│   └── rendering.rs       # SDL2 rendering functions
├── assets/                # Images (road layout, car sprite)
├── target/                # Compiled binaries (Rust build output)
├── .cargo/                # Cargo configuration
├── Cargo.toml             # Project dependencies and metadata
└── README.md              # Project documentation
```

---

## 📄 File-by-File Explanation

### 1. `Cargo.toml` - Project Configuration

```toml
[package]
name = "smart_road"
version = "0.1.0"
edition = "2021"

[dependencies]
sdl2 = { version = "0.34", features = ["image"] }
```

**What it does:**
- Defines project metadata (name, version, Rust edition)
- Declares dependencies: **SDL2** for graphics/window management and image loading
- `features = ["image"]` enables SDL2_image for loading PNG textures

**Why SDL2?**
- Cross-platform graphics library
- Handles window creation, rendering, input events
- Perfect for 2D games/simulations

---

### 2. `src/lib.rs` - Module Organization

```rust
pub mod types;
pub mod path;
pub mod speed_controller;
pub mod collision;
pub mod car;
pub mod radar;
pub mod lanes;
pub mod car_manager;
pub mod rendering;

// Re-export commonly used types
pub use types::{Direction, CollisionStatus, WarningState};
pub use car::Car;
pub use car_manager::CarManager;
pub use rendering::draw_grid;
```

**What it does:**
- Declares all modules (files) in the project
- Re-exports commonly used types so `main.rs` can use them easily
- Acts as the library's public API

**Why this structure?**
- Modular design: each file has a specific responsibility
- Easy to find code (collision detection in `collision.rs`, car logic in `car.rs`)
- Re-exports make imports cleaner in `main.rs`

---

### 3. `src/types.rs` - Core Types and Constants

**Constants:**
```rust
pub const CAR_WIDTH: f32 = 20.0;      // Car width in pixels
pub const CAR_HEIGHT: f32 = 40.0;     // Car height in pixels
pub const NEAR_MISS_RADIUS: f32 = 60.0; // Distance for near-miss detection
```

**Enums:**

1. **`Direction`** - Which way cars can spawn
   - `North`, `South`, `East`, `West`
   - Used when spawning cars (arrow keys)

2. **`WarningState`** - Distance-based warning system
   - `None` - No conflict, normal speed
   - `Green` - 200px away from conflict, slow down
   - `Red` - 100px away, stop completely

3. **`CollisionStatus`** - Collision detection result
   - `None` - Safe distance
   - `NearMiss` - Within 60px (close call)
   - `Collision` - Within 30px (actual collision)

4. **`PathType`** - Type of turn
   - `Straight` - Goes straight through
   - `LeftTurn` - Turns left
   - `RightTurn` - Turns right (highest priority)

5. **`Priority`** - Right-of-way determination
   - `High` - Can proceed
   - `Low` - Must yield

**Structs:**

1. **`DynamicWindow`** - For DWA algorithm
   - `v_min`, `v_max` - Speed range
   - `max_accel` - Maximum acceleration
   - Used to calculate achievable speeds

2. **`SpeedCandidate`** - Speed option evaluated by DWA
   - `speed` - The speed value
   - `score` - Total quality score
   - `path_score`, `obstacle_score`, `speed_preference` - Component scores

**Why these types?**
- Type safety: Rust enums prevent invalid states
- Clear semantics: `WarningState::Red` is clearer than `warning_level == 2`
- Constants centralize magic numbers (easier to tune)

---

### 4. `src/path.rs` - Waypoint Navigation

**Structs:**

1. **`Waypoint`** - A point in 2D space
   ```rust
   pub struct Waypoint {
       pub x: f32,
       pub y: f32,
   }
   ```

2. **`Path`** - Sequence of waypoints
   ```rust
   pub struct Path {
       pub waypoints: Vec<Waypoint>,      // List of points to follow
       pub current_waypoint: usize,        // Index of current target
       pub is_loop: bool,                  // Does path repeat?
   }
   ```

**Key Methods:**

- `get_current_target()` - Returns the waypoint the car is heading toward
- `advance_to_next()` - Moves to next waypoint when reached
- `is_complete()` - Returns true when path is finished

**How it works:**
1. Car spawns at first waypoint
2. Car moves toward `current_waypoint`
3. When within 5px, `advance_to_next()` is called
4. Car moves to next waypoint
5. When last waypoint reached, car becomes inactive

**Why waypoints?**
- Simple path following (no complex pathfinding needed)
- Easy to define lanes (just list waypoints)
- Smooth movement between points

---

### 5. `src/lanes.rs` - Lane Definitions

**What it does:**
Defines 12 lanes total:
- 4 directions (North, South, East, West)
- 3 turn types per direction (Left, Straight, Right)

**Example (North direction):**
```rust
// Left turn: Goes up, then turns left
Path::new(vec![
    Waypoint { x: 525.0, y: -100.0 },  // Start (off-screen bottom)
    Waypoint { x: 525.0, y: 550.0 },   // Enter intersection
    Waypoint { x: -100.0, y: 550.0 },  // Exit left (off-screen)
], false),

// Straight: Goes straight up
Path::new(vec![
    Waypoint { x: 575.0, y: -100.0 },
    Waypoint { x: 575.0, y: 100.0 },
    Waypoint { x: 575.0, y: 1100.0 },
], false),

// Right turn: Goes up, then turns right
Path::new(vec![
    Waypoint { x: 625.0, y: -100.0 },
    Waypoint { x: 625.0, y: 400.0 },
    Waypoint { x: 1200.0, y: 400.0 },
], false),
```

**Why 3 lanes per direction?**
- Realistic: real intersections have multiple lanes
- Allows different turn types from same direction
- Creates more complex conflict scenarios

**Coordinates:**
- Intersection: X: 325-675, Y: 360-700
- Cars spawn off-screen (negative or >1000 coordinates)
- Exit off-screen to simulate continuous traffic

---

### 6. `src/speed_controller.rs` - Smooth Speed Control

**Struct:**
```rust
pub struct SpeedController {
    pub v_min: f32,          // Minimum speed (0.0)
    pub v_max: f32,          // Maximum speed (100.0 px/s)
    pub a_accel: f32,        // Acceleration (100.0 px/s²)
    pub a_brake: f32,        // Deceleration (-1800.0 px/s², very fast!)
    pub v_target: f32,       // Desired speed
    pub current_speed: f32,  // Actual current speed
}
```

**Key Methods:**

1. **`update(dt)`** - Gradually changes speed toward target
   ```rust
   let dv = self.v_target - self.current_speed;
   let dv_limited = if dv > 0.0 {
       dv.min(self.a_accel * dt)  // Can't accelerate faster than limit
   } else {
       dv.max(self.a_brake * dt)  // Can't brake faster than limit
   };
   self.current_speed += dv_limited;
   ```

2. **`update_with_yield(dt, warning_state)`** - Sets target based on warning
   - `Red` → `v_target = 0.0` (stop)
   - `Green` → `v_target = 100.0` (slow down)
   - `None` → `v_target = v_max` (normal speed)

**Why gradual speed changes?**
- Realistic: cars don't instantly change speed
- Smooth animation: no jerky movements
- Prevents sudden stops that cause collisions

**Why -1800.0 for braking?**
- Very fast deceleration to prevent collisions
- Allows cars to stop quickly when needed
- Still gradual (not instant) for smoothness

---

### 7. `src/collision.rs` - SAT Collision Detection

**What is SAT?**
**Separating Axis Theorem** - Tests if two rotated rectangles overlap.

**How it works:**
1. Get 4 axes to test (2 from each rectangle's edges)
2. Project both rectangles onto each axis
3. Check if projections overlap
4. If ANY axis shows separation → rectangles don't intersect
5. If ALL axes show overlap → rectangles intersect

**Struct:**
```rust
pub struct Hitbox {
    pub center: (f32, f32),  // Center position
    pub width: f32,          // Width
    pub height: f32,         // Height
    pub rotation: f32,       // Rotation in radians
}
```

**Key Methods:**

1. **`from_car_position()`** - Standard collision hitbox (1x size)
2. **`from_car_radar()`** - Larger hitbox for prediction (1.5x width, 2x height)
3. **`from_car_radar_intersection()`** - Even larger inside intersection (2.5x both)
4. **`predict_position(velocity, time)`** - Projects hitbox forward in time
5. **`sat_intersect(other)`** - Tests if two hitboxes intersect

**Why different hitbox sizes?**
- **Collision detection**: Small (1x) for actual collisions
- **Radar prediction**: Larger (1.5-2.5x) to predict future collisions early
- **Inside intersection**: Even larger (2.5x) because cars are closer together

**Why SAT?**
- Accurate for rotated rectangles (cars rotate as they turn)
- Efficient: only 4 axes to test
- Standard algorithm for 2D collision detection

---

### 8. `src/radar.rs` - Intersection Monitoring

**What it does:**
- Scans intersection for active cars
- Calculates velocities and directions
- Determines path types (straight/left/right)
- Predicts future conflicts using SAT

**Structs:**

1. **`DetectedCar`** - Snapshot of car in intersection
   ```rust
   pub struct DetectedCar {
       pub car_id: u32,
       pub position: (f32, f32),
       pub velocity: (f32, f32),      // Speed and direction
       pub direction: Direction,       // North/South/East/West
       pub entry_time: f32,            // When entered (for priority)
       pub path_type: PathType,        // Straight/Left/Right
   }
   ```

2. **`RadarSystem`** - Manages detection
   ```rust
   pub struct RadarSystem {
       pub intersection_bounds: (f32, f32, f32, f32),  // x_min, y_min, x_max, y_max
       pub detected_cars: Vec<DetectedCar>,
   }
   ```

**Key Methods:**

1. **`detect_cars(cars)`** - Scans all cars, finds those in intersection
2. **`detect_conflicts(prediction_time)`** - Predicts collisions 1 second ahead
3. **`calculate_priority(car1, car2)`** - Determines who has right-of-way
   - Right turns always win
   - Otherwise, first to arrive wins
4. **`determine_path_type(car)`** - Analyzes waypoints to classify turn type
5. **`calculate_conflict_point(car1, car2)`** - Finds where paths intersect

**Priority Rules:**
```rust
// Right turns always win
if car1.path_type == PathType::RightTurn && car2.path_type != PathType::RightTurn {
    return (Priority::High, Priority::Low);
}
// Otherwise, first to arrive wins
if car1.entry_time < car2.entry_time {
    (Priority::High, Priority::Low)
}
```

**Why radar system?**
- Centralized detection logic
- Builds snapshot of intersection state
- Separates detection from car logic (clean architecture)

---

### 9. `src/car.rs` - Individual Car Entity

**This is the HEART of the simulation!** Each car is an instance of this struct.

**Struct Fields (45 total!):**

**Basic Properties:**
```rust
pub id: u32,                    // Unique identifier
pub pos: (f32, f32),            // Current position (x, y)
pub path: Path,                 // Waypoints to follow
pub speed_controller: SpeedController,  // Speed management
pub active: bool,               // Is car still in simulation?
```

**Path Following:**
```rust
pub s_now: f32,                 // Current distance along path
pub s_target: f32,              // Target distance (150px ahead)
pub t_target: f32,              // Time to reach target
pub kp: f32,                    // Proportional gain (0.8) for speed control
```

**Collision Tracking:**
```rust
pub near_miss_count: u32,       // How many near misses
pub collision_count: u32,       // How many collisions
pub is_colliding: bool,         // Currently colliding?
pub is_near_miss: bool,         // Currently near miss?
```

**Conflict Resolution:**
```rust
pub is_yielding: bool,          // Must yield to another car?
pub conflict_distance: f32,     // Distance to conflict point
pub warning_state: WarningState, // None/Green/Red
pub priority: u32,              // Lower = higher priority
```

**RVO (Reciprocal Velocity Obstacles):**
```rust
pub rvo_velocity: (f32, f32),   // Calculated avoidance velocity
pub avoidance_vectors: Vec<(f32, f32)>,  // Individual avoidance vectors
```

**Emergency Systems:**
```rust
pub emergency_brake_active: bool,  // Emergency brake engaged?
pub time_to_collision: f32,        // TTC in seconds
pub emergency_brake_threshold: f32, // 1.0 seconds
pub is_stopped_car_ahead: bool,    // Stopped car blocking path?
```

**DWA (Dynamic Window Approach):**
```rust
pub dynamic_window: DynamicWindow,  // Speed window calculator
pub best_speed_candidate: Option<SpeedCandidate>,  // Best speed found
```

**State Tracking:**
```rust
pub has_passed_intersection: bool,  // Finished crossing?
pub distance_traveled: f32,         // Total distance (for stuck detection)
pub has_priority_boost: bool,       // Has 30% speed boost?
pub has_predictive_adjustment: bool, // Predictive speed adjustment active?
pub emergency_override_active: bool, // Emergency resolution override?
```

**Key Methods:**

1. **`update(dt)`** - Basic path following (outside intersection)
   - Moves toward current waypoint
   - Updates speed controller
   - Advances waypoints when reached

2. **`calculate_rvo_velocity_simple()`** - RVO avoidance calculation
   - Starts with preferred velocity (toward waypoint)
   - For each nearby higher-priority car:
     - Calculates avoidance vector (perpendicular direction)
     - Applies 50% of avoidance to preferred velocity
   - Returns adjusted velocity

3. **`apply_rvo_velocity()`** - Applies RVO movement
   - Inside intersection: Uses RVO direction if significantly different
   - Outside intersection: Normal path following

4. **`check_emergency_braking()`** - Checks for imminent collision
   - Calculates time-to-collision (TTC)
   - If TTC < 1.0 seconds → activate emergency brake
   - Considers priority: only brake for higher-priority cars

5. **`apply_emergency_brake()`** - Emergency stop
   - If stopped car ahead → stop completely (v_target = 0.0)
   - Otherwise → slow to 10.0 px/s
   - Reduces movement if TTC very low (< 0.5s)

6. **`find_best_speed()`** - DWA speed optimization
   - Samples 5 speeds within dynamic window
   - Evaluates each: path score (40%) + obstacle score (40%) + speed preference (20%)
   - Returns best candidate

7. **`apply_dwa_speed()`** - Applies DWA-selected speed
   - Updates speed controller
   - **CRITICAL**: Only moves if outside intersection (RVO handles movement inside)

8. **`is_in_intersection()`** - Checks if car is in intersection bounds
   - X: 325.0 to 675.0
   - Y: 360.0 to 700.0

**Why so many fields?**
- Each field tracks a specific aspect of car behavior
- Allows complex multi-layer algorithm system
- State tracking prevents bugs (e.g., `has_passed_intersection` prevents double-processing)

---

### 10. `src/car_manager.rs` - The Orchestrator

**This is the BRAIN of the simulation!** Manages all cars and coordinates algorithms.

**Struct Fields:**

**Car Management:**
```rust
pub cars: Vec<Car>,                    // All active cars
pub car_texture: &'a Texture<'a>,      // SDL2 texture for rendering
pub lanes: HashMap<Direction, Vec<Path>>,  // Available lanes
pub next_car_id: u32,                  // Next ID to assign
pub max_cars: usize,                   // Maximum cars (50)
```

**Statistics:**
```rust
pub total_collisions: u32,             // Total collisions ever
pub total_near_misses: u32,            // Total near misses
pub collision_pairs: Vec<(u32, u32)>,  // Currently colliding pairs
pub min_speed: f32,                    // Speed statistics
pub max_speed: f32,
pub total_speed_sum: f32,
```

**Systems:**
```rust
pub radar_system: RadarSystem,         // Intersection monitoring
pub conflict_detector: ConflictDetector,  // SAT collision predictor
pub show_hitboxes: bool,               // Debug visualization
```

**Capacity Management:**
```rust
pub intersection_capacity: usize,      // Max 4 cars in intersection
pub last_entry_time: Option<f32>,      // Rate limiting
pub game_time: f32,                    // Accumulated time
```

**Priority System:**
```rust
pub active_priority_car: Option<u32>,  // Car allowed to proceed
pub priority_boost_flip_count: u32,    // Deadlock detection
pub deadlock_detected: bool,
```

**Key Methods:**

1. **`spawn_car_in_direction(direction)`** - Creates new car
   - Selects lane based on car ID (round-robin: 0,1,2,0,1,2...)
   - Enforces spawn rate limit (333ms between spawns)
   - Initializes car at first waypoint

2. **`update_all(dt)`** - Main update loop (2471 lines!)

   **Phase 1: Global Processing (once per frame)**
   
   a. **Track Intersection Entry/Exit**
      - Records when cars enter (for priority calculation)
      - Cleans up state when cars exit
   
   b. **Radar Scanning**
      ```rust
      self.radar_system.detect_cars(&self.cars);
      ```
      - Finds all cars in intersection
      - Creates `DetectedCar` snapshots
   
   c. **SAT Collision Prediction**
      ```rust
      let conflicts = self.radar_system.detect_conflicts(1.0);
      ```
      - Projects cars 1 second ahead
      - Uses SAT to find intersecting hitboxes
      - Returns conflict pairs
   
   d. **Priority System & Conflict Resolution**
      ```rust
      self.resolve_conflicts(conflicts);
      ```
      - Determines who yields in each conflict
      - Sets `is_yielding` and `warning_state`
      - Selects one "active priority car"
      - Applies 30% speed boost to priority car
   
   e. **Predictive Speed Adjustments**
      ```rust
      self.apply_predictive_speed_adjustments(dt);
      ```
      - Looks 3 seconds ahead
      - High priority: speed up
      - Low priority: slow down preemptively
   
   f. **Emergency Conflict Resolution**
      ```rust
      self.detect_and_resolve_emergency_conflicts();
      ```
      - Detects deadlocks (both cars stopped)
      - Evaluates "clear path score"
      - Forces one car to proceed
   
   g. **Hard Stop Propagation**
      - Identifies hard-stopped cars (yielding with red warning)
      - Propagates stop to cars behind in same lane
      - Creates queueing behavior
   
   h. **Kickstart Stuck Cars**
      - Detects cars stopped for no reason
      - Resumes them if no car ahead
   
   i. **Priority Clearance**
      - If priority car blocked by hard-stopped car in same lane
      - Clears the blocking car

   **Phase 2: Per-Car Update (for each car)**
   
   **Layer 1: Emergency Braking** (Highest Priority)
   ```rust
   if car.check_emergency_braking(&all_cars_data) {
       car.apply_emergency_brake(dt);
       continue;  // Skip rest of update
   }
   ```
   - Checks TTC < 1.0 seconds
   - Immediate stop/slowdown
   - Overrides all other behaviors
   
   **Layer 2: Universal Safe Spacing** (Outside intersection only)
   ```rust
   if !car.is_in_intersection() {
       self.apply_safe_spacing(i, dt, current_count);
   }
   ```
   - Maintains safe distance
   - Prevents >4 cars entering simultaneously
   - Stops if intersection full
   
   **Layer 3: Warning-Based Yield**
   ```rust
   car.speed_controller.update_with_yield(dt, car.warning_state);
   ```
   - Red → Stop (0.0)
   - Green → Slow (100.0)
   - None → Normal (v_max)
   - Inside intersection: Only updates speed (no movement)
   - Outside intersection: Updates speed + moves car
   
   **Layer 4: RVO** (Inside intersection only)
   ```rust
   if car.is_in_intersection() {
       let rvo_velocity = car.calculate_rvo_velocity_simple(dt, &all_cars_data);
       car.apply_rvo_velocity(rvo_velocity, dt);
   }
   ```
   - Calculates avoidance velocity
   - Smoothly avoids higher-priority cars
   - Moves car using RVO direction
   
   **Layer 5: DWA** (Inside intersection only)
   ```rust
   if let Some(best_speed) = car.find_best_speed(dt, &all_cars_data) {
       car.apply_dwa_speed(&best_speed, dt);
   }
   ```
   - Optimizes speed selection
   - Evaluates multiple candidates
   - Only updates speed (RVO handles movement)

   **Phase 3: Final Processing**
   
   - Collision detection (actual collisions, not predictions)
   - Speed statistics update
   - Rendering (handled separately)

3. **`resolve_conflicts(conflicts)`** - Conflict resolution logic
   - For cars in intersection: Sequential priority (one car proceeds)
   - For approaching cars: Distance-based warnings
   - Sets yielding status and warning states

4. **`apply_safe_spacing()`** - Maintains safe distances
   - Stops if intersection full
   - Stops if stopped car ahead in same lane
   - Prevents rear-end collisions

5. **`detect_and_resolve_emergency_conflicts()`** - Deadlock breaker
   - Finds pairs of stopped cars
   - Evaluates "clear path score"
   - Forces one to proceed with override

6. **`apply_predictive_speed_adjustments()`** - Proactive conflict avoidance
   - Predicts conflicts 3 seconds ahead
   - Recursively adjusts speeds
   - High priority speeds up, low priority slows down

**Why this complex structure?**
- **Separation of concerns**: Global processing vs per-car processing
- **Layered system**: Each layer handles specific scenarios
- **Priority system**: Prevents deadlocks and ensures fairness
- **Predictive**: Prevents conflicts before they happen

---

### 11. `src/rendering.rs` - Visual Output

**What it does:**
- Draws cars with proper rotation
- Shows hitboxes (if enabled with H key)
- Displays statistics (collisions, speeds)
- Draws grid overlay (if enabled with G key)

**Key Methods:**

1. **`render_all()`** - Draws all active cars
   - Calculates rotation based on movement direction
   - Flips Y-axis (SDL2 uses top-left origin, game uses bottom-left)
   - Uses `copy_ex()` for rotation

2. **`draw_hitboxes()`** - Debug visualization
   - Collision hitbox: Gray (normal), Yellow (near miss), Red (collision)
   - Radar hitbox: Blue (normal), Yellow (intersection), Orange (yielding), Red (warning), Magenta (emergency brake)

3. **`draw_stats()`** - Statistics display
   - Collisions, near misses, active cars, total spawned
   - Min/max/average speeds
   - Uses custom 8x8 pixel font

4. **`draw_grid()`** - Grid overlay
   - 10x10 grid (100px spacing)
   - Helps visualize coordinates

**Why custom font?**
- No TTF dependency
- Simple pixel-based rendering
- Fast and lightweight

---

### 12. `src/main.rs` - Entry Point

**What it does:**
- Initializes SDL2
- Creates window (1000x1000 pixels)
- Loads textures (road background, car sprite)
- Runs main game loop

**Game Loop:**
```rust
loop {
    // 1. Handle events (keyboard input)
    for event in event_pump.poll_iter() {
        match event {
            Keycode::Up => spawn car North,
            Keycode::Down => spawn car South,
            Keycode::Left => spawn car West,
            Keycode::Right => spawn car East,
            Keycode::R => spawn random,
            Keycode::G => toggle grid,
            Keycode::H => toggle hitboxes,
            Keycode::Escape => exit,
        }
    }
    
    // 2. Calculate delta time
    let dt = last_frame.elapsed().as_secs_f32();
    
    // 3. Update simulation
    car_manager.update_all(dt);
    
    // 4. Render
    canvas.clear();
    canvas.copy(&bg_texture, None, None);
    car_manager.render_all(&mut canvas);
    car_manager.draw_collision_indicators(&mut canvas);
    if show_grid {
        draw_grid(&mut canvas);
    }
    canvas.present();
    
    // 5. Frame rate limiting (16ms = ~60 FPS)
    thread::sleep(Duration::from_millis(16));
}
```

**Why 16ms sleep?**
- Targets 60 FPS (1000ms / 60 = 16.67ms)
- Prevents CPU spinning
- Smooth animation

**Controls:**
- **Arrow Keys**: Spawn car in that direction
- **R**: Spawn random direction
- **G**: Toggle grid
- **H**: Toggle hitboxes
- **ESC**: Exit

---

## 🔄 Algorithm Flow

### Complete Frame Update Sequence

```
Frame Start
│
├─ Phase 1: Global Processing (Once Per Frame)
│  │
│  ├─ 1. Track Intersection Entry/Exit
│  │     └─ Record entry times, clean up exit states
│  │
│  ├─ 2. Radar Scanning
│  │     └─ Detect all cars in intersection
│  │
│  ├─ 3. SAT Collision Prediction
│  │     └─ Predict conflicts 1 second ahead
│  │
│  ├─ 4. Priority System & Conflict Resolution
│  │     ├─ Determine who yields
│  │     ├─ Set warning states (None/Green/Red)
│  │     └─ Select active priority car
│  │
│  ├─ 5. Predictive Speed Adjustments
│  │     └─ Look 3 seconds ahead, adjust speeds
│  │
│  ├─ 6. Emergency Conflict Resolution
│  │     └─ Break deadlocks (both cars stopped)
│  │
│  ├─ 7. Hard Stop Propagation
│  │     └─ Queue cars behind stopped cars
│  │
│  ├─ 8. Kickstart Stuck Cars
│  │     └─ Resume cars stopped for no reason
│  │
│  └─ 9. Priority Clearance
│        └─ Clear blocking cars for priority car
│
├─ Phase 2: Per-Car Update (For Each Car)
│  │
│  ├─ Skip if hard-stopped or passed intersection
│  │
│  ├─ Layer 1: Emergency Braking? (Highest Priority)
│  │     ├─ If TTC < 1.0s → Apply emergency brake
│  │     └─ Skip to next car
│  │
│  ├─ Layer 2: Safe Spacing? (Outside intersection only)
│  │     └─ Maintain safe distance, prevent >4 cars
│  │
│  ├─ Layer 3: Warning-Based Yield
│  │     ├─ Inside intersection: Update speed only
│  │     └─ Outside intersection: Update speed + move
│  │
│  ├─ Layer 4: RVO (Inside intersection only)
│  │     ├─ Calculate avoidance velocity
│  │     └─ Apply RVO movement
│  │
│  └─ Layer 5: DWA (Inside intersection only)
│        ├─ Find best speed
│        └─ Apply speed (no movement - RVO handles it)
│
└─ Phase 3: Final Processing
   ├─ Check actual collisions
   ├─ Update speed statistics
   └─ Render (handled in main loop)
```

---

## 🧠 Key Algorithms Explained

### 1. SAT (Separating Axis Theorem)

**Purpose:** Detect if two rotated rectangles intersect.

**How it works:**
1. Get 4 axes (2 from each rectangle's edges)
2. Project both rectangles onto each axis
3. Check if projections overlap
4. If ANY axis shows separation → no intersection
5. If ALL axes show overlap → intersection

**Why it's used:**
- Cars are rotated rectangles
- Need to predict future collisions
- Standard algorithm for 2D collision detection

**Example:**
```
Car 1: Rotated 45°, at (500, 500)
Car 2: Rotated 0°, at (520, 500)

Test axis 1 (Car 1's first edge): Overlap ✓
Test axis 2 (Car 1's second edge): Overlap ✓
Test axis 3 (Car 2's first edge): Overlap ✓
Test axis 4 (Car 2's second edge): Overlap ✓

Result: All axes overlap → COLLISION!
```

---

### 2. RVO (Reciprocal Velocity Obstacles)

**Purpose:** Smooth collision avoidance for multiple cars.

**Key Concepts:**
- **Preferred velocity**: Where car wants to go (toward waypoint)
- **Avoidance vector**: Direction to move away from other cars
- **Reciprocal**: Both cars adjust (share responsibility)

**How it works:**
1. Calculate preferred velocity (direction × speed)
2. For each nearby higher-priority car:
   - Calculate avoidance vector (perpendicular direction)
   - Strength depends on distance and TTC
   - Apply 50% of avoidance to preferred velocity
3. Result: Smooth velocity that avoids collisions

**Example:**
```
Car A wants to go: (100, 0)  // Right at 100 px/s
Car B is ahead:    (110, 10) // Slightly to the right

Avoidance vector:  (0, -50)  // Move left
Apply 50%:         (100, -25) // Adjusted velocity

Result: Car A moves right but slightly up to avoid Car B
```

**Advantages:**
- Natural-looking avoidance
- Works well in crowded intersections
- Smooth transitions (no sudden stops)

---

### 3. DWA (Dynamic Window Approach)

**Purpose:** Select optimal speed by evaluating multiple candidates.

**Key Concepts:**
- **Dynamic window**: Range of achievable speeds
- **Multi-criteria evaluation**: Path + Obstacle + Speed preference
- **Best candidate selection**: Highest total score

**How it works:**
1. Calculate speed window:
   - `v_min = current_speed - max_decel * dt`
   - `v_max = current_speed + max_accel * dt`
2. Sample 5 speeds within window
3. Evaluate each candidate:
   - **Path score (40%)**: How well speed follows path
   - **Obstacle score (40%)**: How safe from obstacles
   - **Speed preference (20%)**: How close to desired speed
4. Select speed with highest total score

**Example:**
```
Current speed: 80 px/s
Speed window: 60-100 px/s (can brake to 60, accelerate to 100)

Candidates:
- 60 px/s: path=0.7, obstacle=1.0, preference=0.6 → score=0.78
- 70 px/s: path=0.8, obstacle=0.9, preference=0.7 → score=0.81
- 80 px/s: path=0.9, obstacle=0.8, preference=0.8 → score=0.84 ← BEST
- 90 px/s: path=1.0, obstacle=0.6, preference=0.9 → score=0.78
- 100 px/s: path=1.0, obstacle=0.4, preference=1.0 → score=0.72

Selected: 80 px/s (best balance)
```

**Advantages:**
- Finds speeds that are both safe and efficient
- Adapts to changing conditions
- Works well with RVO

---

### 4. Priority System

**Purpose:** Determine right-of-way when paths conflict.

**Rules:**
1. Right turns always win
2. First to arrive gets priority (entry time)
3. Lower numeric priority value = higher priority

**How it works:**
```rust
// Right turn check
if car1.path_type == RightTurn && car2.path_type != RightTurn {
    return (High, Low);  // Car 1 wins
}

// Arrival time check
if car1.entry_time < car2.entry_time {
    return (High, Low);  // Car 1 arrived first
}
```

**Implementation:**
- Calculates priority for each conflict pair
- Sets `is_yielding` on lower-priority car
- Selects one "active priority car" to proceed
- Applies 30% speed boost to priority car

**Example:**
```
Car A: Right turn, entered at 5.2s
Car B: Straight, entered at 5.0s

Priority: Car A wins (right turn always wins)
Result: Car B yields, Car A proceeds with 30% boost
```

---

## 📊 Data Flow

### Car Spawning
```
User presses arrow key
  ↓
main.rs: spawn_car_in_direction()
  ↓
car_manager.rs: spawn_car_in_direction()
  ├─ Select lane (round-robin: 0,1,2,0,1,2...)
  ├─ Get path from lanes HashMap
  ├─ Create Car at first waypoint
  └─ Add to cars Vec
```

### Car Update
```
car_manager.rs: update_all(dt)
  ↓
For each car:
  ├─ Check if active
  ├─ Track intersection entry/exit
  ├─ Apply 5-layer system:
  │   ├─ Layer 1: Emergency brake?
  │   ├─ Layer 2: Safe spacing?
  │   ├─ Layer 3: Warning yield
  │   ├─ Layer 4: RVO
  │   └─ Layer 5: DWA
  └─ Update position and speed
```

### Conflict Detection
```
radar_system.detect_cars()
  ↓
For each car in intersection:
  ├─ Create DetectedCar snapshot
  ├─ Calculate velocity
  ├─ Determine path type
  └─ Store in detected_cars Vec
  ↓
radar_system.detect_conflicts(1.0)
  ↓
For each pair of detected cars:
  ├─ Project positions 1 second ahead
  ├─ Create hitboxes (2x size)
  ├─ Use SAT to test intersection
  └─ Return conflict pairs
  ↓
car_manager.resolve_conflicts()
  ↓
For each conflict:
  ├─ Calculate priority
  ├─ Set yielding status
  ├─ Set warning state
  └─ Select active priority car
```

### Rendering
```
main.rs: game loop
  ↓
canvas.clear()
  ↓
canvas.copy(bg_texture)  // Draw background
  ↓
car_manager.render_all()
  ├─ For each active car:
  │   ├─ Calculate rotation
  │   ├─ Flip Y-axis
  │   └─ canvas.copy_ex() with rotation
  ↓
car_manager.draw_collision_indicators()
  ├─ If show_hitboxes:
  │   ├─ Draw collision hitboxes
  │   ├─ Draw radar hitboxes
  │   └─ Draw statistics
  ↓
if show_grid:
  draw_grid()  // Draw 10x10 grid
  ↓
canvas.present()  // Show frame
```

---

## 🎓 Key Concepts Summary

1. **Multi-Layer System**: 5 layers handle different scenarios (emergency → spacing → yield → RVO → DWA)

2. **Two-Phase Processing**: Global (once per frame) + Per-car (for each car)

3. **Priority System**: Right turns win, then first-come-first-served

4. **Predictive**: Looks ahead to prevent conflicts before they happen

5. **Gradual Changes**: Speed controller ensures smooth acceleration/deceleration

6. **State Tracking**: Many fields track car state to prevent bugs

7. **Capacity Management**: Maximum 4 cars in intersection, rate limiting

8. **Deadlock Prevention**: Emergency resolution breaks stuck situations

---

## 🔧 Constants and Tuning Values

**Intersection:**
- Bounds: X: 325-675, Y: 360-700
- Capacity: 4 cars maximum
- Entry rate: 0.05 seconds between entries

**Car:**
- Size: 20×40 pixels
- Max speed: 100 px/s
- Acceleration: 100 px/s²
- Deceleration: -1800 px/s² (very fast!)

**Collision:**
- Collision radius: 30 pixels
- Near miss radius: 60 pixels
- Emergency brake threshold: 1.0 seconds TTC

**Algorithms:**
- SAT prediction time: 1.0 seconds
- Predictive adjustment: 3.0 seconds ahead
- Priority boost: 30% (130 px/s max)

---

## 🎯 Why This Architecture?

1. **Modular**: Each file has a clear responsibility
2. **Extensible**: Easy to add new algorithms or features
3. **Maintainable**: Code is organized and well-commented
4. **Performant**: Efficient algorithms (SAT, RVO, DWA)
5. **Realistic**: Smooth movement, proper physics
6. **Robust**: Multiple safety systems prevent collisions

---

This is a sophisticated traffic simulation that combines multiple algorithms to create realistic and safe behavior. The code is well-structured, with clear separation of concerns and comprehensive state tracking.

Good luck with your mentor audit! 🚗💨

