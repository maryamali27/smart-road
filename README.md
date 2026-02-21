# Smart Intersection Simulator

A traffic simulation that brings a 4-way intersection to life with intelligent, self-navigating vehicles. Built in Rust with SDL2, it demonstrates collision avoidance and traffic flow management in real time.

![Traffic Simulation Demo](assets/road-layout.png)

## Features

- **Autonomous Vehicle Navigation**: Multiple vehicles navigate the intersection using waypoint-based pathfinding
- **Collision Detection (SAT)**: Separating Axis Theorem for accurate rectangle-based collision checks
- **Layered Safety Systems**: Pairwise distance correction and emergency braking prevent collisions
- **Live Statistics**: Tracks collisions, near misses, speeds, and crossing times
- **Debug Visualization**: Toggle hitbox overlays and grid display
- **Multi-Direction Spawning**: Spawn cars from any of the 4 directions or randomly

## Setup

### Requirements
- Rust (2021 edition or later)
- SDL2 and SDL2_image development libraries

### Installing SDL2

**Windows (vcpkg)**
```powershell
git clone https://github.com/Microsoft/vcpkg.git
.\vcpkg\bootstrap-vcpkg.bat
.\vcpkg\vcpkg install sdl2:x64-windows sdl2-image:x64-windows
$env:VCPKG_ROOT = "C:\path\to\vcpkg"
```

**Linux (Debian/Ubuntu)**
```bash
sudo apt install libsdl2-dev libsdl2-image-dev
```

**macOS**
```bash
brew install sdl2 sdl2_image
```

### Build and Run

```bash
cargo build            # debug build
cargo build --release  # optimized build
cargo run              # run (or cargo run --release)
```

## Controls

| Key | Action |
|-----|--------|
| Arrow Keys | Spawn a vehicle from that direction |
| R | Spawn a vehicle from a random direction |
| G | Toggle grid overlay |
| H | Toggle hitbox visualization |
| ESC | Exit simulation |

## How It Works

Cars spawn from one of four directions, follow predefined lane waypoints through the intersection, and exit on the other side. A speed controller handles acceleration and braking, while a pairwise distance correction loop prevents cars from overlapping. Collision detection uses SAT (Separating Axis Theorem) on oriented bounding boxes.

On exit, the simulation prints statistics: total collisions, near misses, vehicles spawned, speed ranges, and crossing times.

## Project Structure

```
src/
├── main.rs                  # Entry point, SDL event loop
├── lib.rs                   # Module declarations
├── car.rs                   # Car struct, movement, collision checks
├── collision.rs             # Hitbox and SAT collision detection
├── lanes.rs                 # Lane and waypoint definitions
├── path.rs                  # Path/waypoint navigation
├── rendering.rs             # SDL2 rendering (road, cars, debug overlays)
├── speed_controller.rs      # Acceleration, braking, speed limits
├── types.rs                 # Shared types and constants
└── car_controller/
    ├── mod.rs               # Carcontroller struct and setup
    ├── spawn.rs             # Vehicle spawning logic
    ├── update.rs            # Main simulation update loop
    ├── collision.rs         # Pairwise collision checking
    ├── path.rs              # Car separation calculations
    └── stats.rs             # Speed and crossing time statistics
```

## Contributors

- Maryam Ali
- Alya Hasan
