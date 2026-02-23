// Main entry point for the Smart Road Traffic Simulation
// Handles SDL initialization and the main game loop
extern crate sdl2;

use sdl2::event::Event;
use sdl2::keyboard::Keycode;
use sdl2::image::LoadTexture;
use std::time::Duration;

use smart_road::{Carcontroller, Direction, draw_grid, draw_final_stats};

fn main() -> Result<(), String> {
    // Print control instructions
    println!("\n=== Smart Road Traffic Simulation ===");
    println!("Controls:");
    println!("- Arrow Keys: Spawn vehicles from corresponding directions");
    println!("- R: Random vehicle spawn");
    println!("- G: Toggle grid display");
    println!("- H: Show/hide collision boundaries");
    println!("- ESC: Show statistics (press again to exit)");
    println!("====================================\n");

    // Initialize SDL2
    let sdl_context = sdl2::init()?;
    let video_subsystem = sdl_context.video()?;

    // Create window
    let window = video_subsystem
        .window("Smart Road Traffic Simulation", 800, 800)
        .position_centered()
        .opengl()
        .build()
        .map_err(|e| e.to_string())?;

    let mut canvas = window.into_canvas().build().map_err(|e| e.to_string())?;
    canvas.set_blend_mode(sdl2::render::BlendMode::Blend);

    // Load textures
    let texture_creator = canvas.texture_creator();
    let bg_texture = texture_creator.load_texture("assets/road-layout.png")?;
    let car_texture = texture_creator.load_texture("assets/car.png")?;
    let blue_texture = texture_creator.load_texture("assets/blue.png")?;
    let yellow_texture = texture_creator.load_texture("assets/yellow.png")?;

    // Create car controller with all three textures
    let mut car_controller = Carcontroller::new(vec![&car_texture, &blue_texture, &yellow_texture]);

    // Debug toggles
    let mut show_grid = false;
    let mut paused = false;

    // Timing
    let mut last_frame = std::time::Instant::now();
    let mut event_pump = sdl_context.event_pump()?;

    // Main game loop
    'running: loop {
        // Handle events
        for event in event_pump.poll_iter() {
            match event {
                Event::Quit { .. } => break 'running,
                Event::KeyDown {
                    keycode: Some(Keycode::Escape),
                    ..
                } => {
                    if paused {
                        // If stats are showing, exit the program
                        break 'running;
                    } else {
                        // Show stats overlay
                        paused = true;
                        car_controller.set_paused(true);
                    }
                },
                Event::KeyDown { keycode: Some(key), .. } => {
                    match key {
                        Keycode::Up => car_controller.spawn_car_in_direction(Direction::North),
                        Keycode::Down => car_controller.spawn_car_in_direction(Direction::South),
                        Keycode::Left => car_controller.spawn_car_in_direction(Direction::West),
                        Keycode::Right => car_controller.spawn_car_in_direction(Direction::East),
                        Keycode::R => car_controller.spawn_car_random(),
                        Keycode::G => show_grid = !show_grid,
                        Keycode::H => car_controller.toggle_hitboxes(),
                        _ => {}
                    }
                },
                _ => {}
            }
        }

        // Update timing
        let dt = last_frame.elapsed().as_secs_f32();
        last_frame = std::time::Instant::now();

        // Only update simulation if not paused
        if !paused {
            // Update all cars
            car_controller.update_all(dt);
            // Update speed statistics
            car_controller.update_speed_stats();
            // Update crossing time statistics
            car_controller.update_crossing_time_stats();
        }

        // Render
        canvas.clear();
        canvas.copy(&bg_texture, None, None)?;
        car_controller.render_all(&mut canvas)?;
        car_controller.draw_collision_indicators(&mut canvas)?;
        
        if show_grid {
            draw_grid(&mut canvas)?;
        }

        // Draw statistics overlay if paused
        if paused {
            draw_final_stats(&mut canvas, &car_controller)?;
        }

        canvas.present();
        ::std::thread::sleep(Duration::from_millis(16));
    }

    // Print stats to terminal when program closes
    let (collisions, near_misses, active_cars, total_spawned, total_passed) = car_controller.get_stats();
    let (min_speed, max_speed, avg_speed) = car_controller.get_speed_stats();
    let (min_crossing_time, max_crossing_time) = car_controller.get_recent_crossing_time_stats();

    println!("\n=== Simulation Statistics ===");
    println!("Collisions: {}", collisions);
    println!("Near Misses: {}", near_misses);
    println!("Active Cars: {}", active_cars);
    println!("Total Spawned: {}", total_spawned);
    println!("Total Passed: {}", total_passed);
    println!("Min Speed: {:.1} px/s", min_speed);
    println!("Max Speed: {:.1} px/s", max_speed);
    println!("Avg Speed: {:.1} px/s", avg_speed);
    println!("Min Crossing Time: {:.2}s", min_crossing_time);
    println!("Max Crossing Time: {:.2}s", max_crossing_time);
    println!("===========================\n");

    Ok(())
}