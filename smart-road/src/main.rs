use sdl2::event::Event;
use sdl2::keyboard::Keycode;
use sdl2::image::LoadTexture;
use std::time::{Duration, Instant};
use std::time::SystemTime;

mod car;
mod physics;
mod rendering;
mod statistics;
mod collision;
mod types;
mod path;

use car::CarManager;
use rendering::Renderer;
use statistics::StatisticsManager;
use types::Direction;

fn main() -> Result<(), String> {
    // Initialize SDL2
    let sdl_context = sdl2::init()?;
    let video_subsystem = sdl_context.video()?;
    
    // Create window
    let window = video_subsystem
        .window("Smart Road Intersection - Final Implementation", 800, 800)
        .position_centered()
        .build()
        .map_err(|e| e.to_string())?;
    
    let mut canvas = window.into_canvas().build().map_err(|e| e.to_string())?;

    // Load textures
    let texture_creator = canvas.texture_creator();
    let vehicle_texture = texture_creator.load_texture("assets/vehicle/redCar.png")?;
    let road_texture = texture_creator.load_texture("assets/roud.png")?;

    // Initialize managers
    let mut car_manager = CarManager::new();
    let mut renderer = Renderer::new();
    let mut stats_manager = StatisticsManager::new();
    
    // Set up event pump
    let mut event_pump = sdl_context.event_pump()?;
    let mut running = true;
    let mut random_spawning = false; // Start with random spawning disabled
    let mut last_spawn_time = Instant::now();
    let mut last_time = get_time();
    
    println!("Smart Intersection Simulation Started!");
    println!("Controls:");
    println!("  Arrow Keys: Spawn vehicles from specific directions");
    println!("  R: Toggle random vehicle spawning");
    println!("  G: Toggle grid display");
    println!("  H: Toggle hitbox display");
    println!("  ESC: Exit and show statistics");
    
    // Main game loop
    while running {
        let frame_start = Instant::now();
        let current_time = get_time();
        let dt = (current_time - last_time) as f32;
        last_time = current_time;
        
        // Handle events
        for event in event_pump.poll_iter() {
            match event {
                Event::Quit { .. } 
                | Event::KeyDown { keycode: Some(Keycode::Escape), .. } => {
                    running = false;
                },
                Event::KeyDown { keycode: Some(Keycode::Up), .. } => {
                    car_manager.spawn_vehicle(Direction::South, current_time, &mut stats_manager);
                },
                Event::KeyDown { keycode: Some(Keycode::Down), .. } => {
                    car_manager.spawn_vehicle(Direction::North, current_time, &mut stats_manager);
                },
                Event::KeyDown { keycode: Some(Keycode::Right), .. } => {
                    car_manager.spawn_vehicle(Direction::West, current_time, &mut stats_manager);
                },
                Event::KeyDown { keycode: Some(Keycode::Left), .. } => {
                    car_manager.spawn_vehicle(Direction::East, current_time, &mut stats_manager);
                },
                Event::KeyDown { keycode: Some(Keycode::R), .. } => {
                    random_spawning = !random_spawning;
                },
                Event::KeyDown { keycode: Some(Keycode::G), .. } => {
                    renderer.show_grid = !renderer.show_grid;
                },
                Event::KeyDown { keycode: Some(Keycode::H), .. } => {
                    renderer.show_hitboxes = !renderer.show_hitboxes;
                },
                _ => {}
            }
        }
        
        // Random spawning
        if random_spawning && last_spawn_time.elapsed().as_millis() > 333 {
            let directions = [Direction::North, Direction::South, Direction::East, Direction::West];
            let dir = directions[rand::random::<usize>() % directions.len()];
            car_manager.spawn_vehicle(dir, current_time, &mut stats_manager);
            last_spawn_time = Instant::now();
        }
        
        // Update vehicles with physics
        car_manager.update_vehicles(current_time, dt, &mut stats_manager);
        
        // Check for collisions and close calls
        let collisions = car_manager.detect_collisions();
        let close_calls = car_manager.detect_close_calls();
        
        // Process collisions
        for collision in &collisions {
            stats_manager.add_collision(collision);
            println!("CRITICAL ERROR: COLLISION DETECTED between vehicles {:?} at time {:.2}",
                     collision.vehicle_ids, collision.time);
        }

        // Process close calls
        for close_call in &close_calls {
            stats_manager.add_close_call(close_call);
        }
        
        // Update statistics
        stats_manager.update_stats(
            &car_manager.vehicles,
            current_time,
            car_manager.get_active_vehicles()
        );
        stats_manager.update_completed_stats(current_time);
        
        // Render everything
        renderer.render_background(&mut canvas, Some(&road_texture))?;
        car_manager.render_vehicles(&mut canvas, Some(&vehicle_texture))?;
        renderer.render_grid(&mut canvas)?;
        renderer.render_hitboxes(&mut canvas, &car_manager.vehicles)?;
        
        canvas.present();
        
        // Cap at ~60 FPS
        let frame_duration = frame_start.elapsed();
        let target_frame_time = Duration::from_millis(16);
        if frame_duration < target_frame_time {
            std::thread::sleep(target_frame_time - frame_duration);
        }
    }
    
    // Display final statistics
    println!("\n{}", stats_manager.generate_final_report());
    
    // Show final statistics window (simulated with console output)
    println!("\n=== FINAL STATISTICS WINDOW ===");
    println!("Max vehicles passed: {}", stats_manager.stats.total_vehicles_processed);
    println!("Max velocity: {:.2}", stats_manager.stats.max_velocity);
    println!("Min velocity: {:.2}", stats_manager.stats.min_velocity);
    println!("Max time: {:.2}s", stats_manager.stats.max_time);
    println!("Min time: {:.2}s", stats_manager.stats.min_time);
    println!("Close calls: {}", stats_manager.stats.close_calls);
    println!("===============================");
    
    Ok(())
}

fn get_time() -> f64 {
    SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .expect("Time went backwards")
        .as_secs_f64()
}