# Smart Road Traffic Simulation

A real-time traffic simulation system that demonstrates intelligent vehicle behavior at a 4-way intersection using advanced collision avoidance algorithms. Watch cars navigate safely through the intersection with realistic movement, priority-based yielding, and smooth path following.

![Traffic Simulation](assets/road-layout.png)

## Features

- **Real-time Traffic Simulation**: Watch multiple cars navigate a 4-way intersection simultaneously
- **Intelligent Collision Avoidance**: Cars use multiple algorithms to avoid collisions naturally
- **Priority-Based System**: Right-of-way rules determine which cars proceed first
- **Smooth Movement**: Realistic acceleration, deceleration, and path following
- **Visual Debugging**: Toggle hitboxes and grid overlay to see how the system works
- **Statistics Tracking**: Monitor collisions, near misses, and speed statistics

## Installation

### Prerequisites

- [Rust](https://www.rust-lang.org/tools/install) (latest stable version)
- SDL2 development libraries

### Installing SDL2

**Windows:**
- Download SDL2 development libraries from [libsdl.org](https://www.libsdl.org/download-2.0.php)
- Extract and place DLLs in your project directory or system PATH

**Linux (Ubuntu/Debian):**
```bash
sudo apt-get install libsdl2-dev libsdl2-image-dev
```

**macOS:**
```bash
brew install sdl2 sdl2_image
```

### Building the Project

```bash
# Clone the repository
git clone <repository-url>
cd smart-road

# Build and run
cargo run --release
```

## Usage

### Controls

| Key | Action |
|-----|--------|
| **Arrow Keys** | Spawn a car from that direction (Up/Down/Left/Right) |
| **R** | Spawn a car in a random direction |
| **G** | Toggle grid overlay |
| **H** | Toggle hitbox visualization (shows collision detection areas) |
| **ESC** | Exit the program |

### Statistics

When you exit the program (ESC or close window), statistics are printed to the terminal:
- Total collisions
- Near misses
- Active cars
- Total cars spawned
- Min/Max/Average speeds

## How It Works

The simulation uses a multi-layered approach combining several algorithms to create realistic traffic behavior:

### Core Algorithms

#### 1. **SAT (Separating Axis Theorem)**
Predicts potential collisions by checking if car hitboxes will overlap in the future. This allows the system to prevent collisions before they happen.

#### 2. **RVO (Reciprocal Velocity Obstacles)**
Enables smooth collision avoidance inside the intersection. Each car calculates where it wants to go and adjusts its path to avoid other cars, creating natural-looking avoidance behavior.

#### 3. **DWA (Dynamic Window Approach)**
Optimizes speed selection by testing multiple speed options and choosing the one that best balances safety, path following, and efficiency.

#### 4. **Priority System**
Determines right-of-way when car paths conflict:
- Right turns have highest priority
- First car to arrive gets priority
- Lower priority cars yield to higher priority cars

### System Flow

The simulation runs in three main phases:

1. **Global Processing**: Detects conflicts, determines priorities, and resolves deadlocks
2. **Per-Car Updates**: Each car goes through a 5-layer system:
   - Emergency braking (if collision imminent)
   - Safe spacing (outside intersection)
   - Speed control based on warnings
   - RVO movement (inside intersection)
   - DWA speed optimization (inside intersection)
3. **Final Processing**: Collision detection, statistics updates, and rendering

## Technical Details

### Performance
- **Frame Rate**: ~60 FPS (16ms per frame)
- **Intersection Capacity**: Maximum 4 cars at once
- **Entry Rate Limit**: 0.05 seconds between cars entering

### Physics
- **Max Car Speed**: 100.0 pixels/second
- **Max Acceleration**: 100.0 pixels/second²
- **Max Deceleration**: -1800.0 pixels/second²
- **Collision Radius**: 30 pixels
- **Near Miss Radius**: 60 pixels
- **Emergency Brake Threshold**: Time-to-collision < 1.0 seconds

### Intersection Boundaries
- X: 325.0 to 675.0 pixels
- Y: 360.0 to 700.0 pixels

## Project Structure

```
smart-road/
├── src/
│   ├── main.rs              # SDL2 initialization and main game loop
│   ├── car_manager.rs       # Manages all cars, conflict resolution
│   ├── car.rs               # Individual car entity with movement logic
│   ├── radar.rs             # Detects cars and predicts conflicts
│   ├── collision.rs         # SAT collision detection
│   ├── speed_controller.rs  # Smooth acceleration/deceleration
│   ├── path.rs              # Waypoint-based path following
│   ├── lanes.rs             # Defines all 12 lanes (4 directions × 3 turn types)
│   ├── types.rs             # Core types and constants
│   └── rendering.rs         # SDL2 rendering functions
├── assets/
│   ├── road-layout.png      # Intersection background
│   └── car.png              # Car sprite
└── Cargo.toml               # Rust project configuration
```

## Requirements

- Rust 2021 edition or later
- SDL2 with image support
- Assets folder with `road-layout.png` and `car.png`

## License

This project is open source and available for educational purposes.

## Contributing

Contributions are welcome! Feel free to submit issues or pull requests.

---

**Note**: This is a simulation project demonstrating various pathfinding and collision avoidance algorithms. The algorithms are simplified versions optimized for real-time performance in a game-like environment.
