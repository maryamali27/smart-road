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
2. Download SDL2 development libraries from [libsdl.org](https://www.libsdl.org/)

#### Linux (Debian/Ubuntu)
```bash
sudo apt update
sudo apt install libsdl2-dev libsdl2-image-dev
```

#### macOS
```bash
brew install sdl2 sdl2_image
```

### Building the Project

```bash
git clone https://github.com/yourusername/smart-road.git
cd smart-road
cargo build --release
cargo run --release

//or can without --release
```

##  How to Use

### Controls
- **Arrow Keys**: Spawn vehicles from corresponding directions
- **R**: Random vehicle spawn
- **G**: Toggle grid display
- **H**: Show/hide collision boundaries
- **ESC**: Exit simulation

### Understanding the Output
When exiting, the simulation provides comprehensive statistics including:
- Collision counts
- Near-miss incidents
- Vehicle metrics
- Performance benchmarks

##  Technical Implementation

### Key Technologies

1. **Collision Prediction (SAT)**
   - Advanced geometry for early collision detection
   - Predictive path analysis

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

##  Project Structure

```
smart-road/
├── src/
│   ├── main.rs              # Core application loop
│   ├── car_controller.rs       # Vehicle orchestration
│   ├── car.rs               # Vehicle logic
│   ├── radar.rs             # Environment scanning
│   ├── collision.rs         # Collision detection
│   ├── speed_controller.rs  # Movement dynamics
│   ├── path.rs              # Navigation paths
│   ├── lanes.rs             # Road definitions
│   ├── types.rs             # Data structures
│   └── rendering.rs         # Visual output
└── assets/                 # Game assets
```

##  Requirements

- Rust 2021+
- SDL2 with image support
- Asset files in `assets/` directory

## Done By 
- Maryam Ali
- Alya Hasan
