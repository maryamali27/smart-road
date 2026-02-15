# 🚦 Smart Intersection Simulator

Experience a sophisticated traffic simulation that brings a 4-way intersection to life with intelligent, self-navigating vehicles. This Rust-powered visualization demonstrates cutting-edge collision avoidance and traffic management algorithms in action.

![Traffic Simulation Demo](assets/road-layout.png)

## 🚀 Core Features

- **Dynamic Vehicle Navigation**: Watch as multiple vehicles autonomously navigate the intersection
- **Advanced Collision Prevention**: Multiple safety layers ensure smooth traffic flow
- **Smart Right-of-Way**: Realistic priority system for natural traffic behavior
- **Performance Optimized**: Maintains high frame rates even with multiple vehicles
- **Debug Visualization**: Toggle visual aids to understand the underlying mechanics
- **Comprehensive Metrics**: Detailed performance and safety statistics

## 🛠️ Setup Guide

### System Requirements
- Rust (latest stable version)
- SDL2 development libraries

### Installation Steps

#### Windows Setup
1. Install Rust from [rustup.rs](https://rustup.rs/)
2. Install vcpkg for Windows:
   ```powershell
   git clone https://github.com/Microsoft/vcpkg.git
   .\vcpkg\bootstrap-vcpkg.bat
   ```
3. Install SDL2 and SDL2_image:
   ```powershell
   .\vcpkg\vcpkg install sdl2:x64-windows sdl2-image:x64-windows
   ```
4. Set the VCPKG_ROOT environment variable:
   ```powershell
   $env:VCPKG_ROOT = "C:\path\to\vcpkg"
   ```

#### Linux (Debian/Ubuntu)
```bash
# Install dependencies
sudo apt update
sudo apt install libsdl2-dev libsdl2-image-dev
```

#### macOS
```bash
# Install dependencies
brew install sdl2 sdl2_image
```

### Building and Running

```bash
git clone https://github.com/yourusername/smart-road.git
cd smart-road

# Build in debug mode (faster compilation)
cargo build

# Or build in release mode (optimized performance)
cargo build --release

# Run the simulation
cargo run  # or cargo run --release for optimized version
```

## 🎮 How to Use

### Controls
- **Arrow Keys (↑, →, ↓, ←)**: Spawn vehicles from corresponding directions
- **R**: Random vehicle spawn
- **G**: Toggle grid display
- **H**: Show/hide collision boundaries
- **ESC**: Exit simulation

### Understanding the Simulation
- Vehicles automatically navigate the intersection using intelligent pathfinding
- The system prevents collisions using advanced algorithms
- Different colored vehicles represent different directions of travel
- The grid helps visualize the underlying coordinate system

### Understanding the Output
When exiting, the simulation provides comprehensive statistics including:
- **Collision counts**: Number of collisions that occurred
- **Near-miss incidents**: Close calls between vehicles
- **Vehicle metrics**: Total spawned, active vehicles
- **Speed statistics**: Min, max, and average speeds
- **Crossing times**: Performance metrics for intersection navigation

## 🏗️ Technical Implementation

### Key Technologies

1. **Collision Prediction (SAT)**
   - Advanced geometry for early collision detection
   - Predictive path analysis
   - Continuous collision detection

2. **Dynamic Path Adjustment (RVO)**
   - Smooth velocity-based navigation
   - Natural avoidance behaviors

3. **Intelligent Speed Control (DWA)**
   - Real-time speed optimization
   - Safety-first velocity planning

4. **Smart Priority System**
   - Right-turn priority
   - First-come-first-served logic
   - Deadlock resolution

### Performance Metrics
- Target: 60 FPS (16ms/frame)
- Max vehicles in intersection: 4
- Minimum spawn interval: 0.05s

## Project Structure

```
smart-road/
├── src/
│   ├── main.rs                 # Application entry point and SDL setup
│   ├── lib.rs                  # Library root and module declarations
│   ├── car.rs                  # Core vehicle logic and behavior
│   ├── collision.rs            # Collision detection system
│   ├── lanes.rs                # Road and lane definitions
│   ├── path.rs                 # Pathfinding and navigation
│   ├── radar.rs                # Environment scanning and perception
│   ├── rendering.rs            # SDL2-based visualization
│   ├── speed_controller.rs     # Vehicle movement and dynamics
│   ├── types.rs                # Common types and constants
│   └── car_controller/         # Advanced vehicle control systems
│       ├── mod.rs              # Module exports and organization
│       ├── collision.rs        # Collision prediction and avoidance
│       ├── conflict.rs         # Intersection conflict resolution
│       ├── emergency.rs        # Emergency braking and safety systems
│       ├── path.rs             # Path planning and following
│       ├── predictive.rs       # Predictive control algorithms
│       ├── priority.rs         # Right-of-way and priority rules
│       ├── spacing.rs          # Vehicle spacing and following distance
│       └── stats.rs            # Performance metrics and statistics
├── assets/                     # Game assets (images, sounds, etc.)
└── Cargo.toml                  # Project configuration and dependencies
```

## Requirements

- Rust 2021+
- SDL2 with image support
- Asset files in `assets/` directory

## Contributors

- Maryam Ali
- Alya Hasan
