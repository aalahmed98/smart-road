// Main entry point for the Smart Road Traffic Simulation
// Handles SDL initialization and the main game loop

extern crate sdl2;

use sdl2::event::Event;
use sdl2::keyboard::Keycode;
use sdl2::image::LoadTexture;
use std::time::Duration;

use smart_road::{CarManager, Direction, draw_grid};

fn main() -> Result<(), String> {
    // Initialize SDL2
    let sdl_context = sdl2::init()?;
    let video_subsystem = sdl_context.video()?;

    // Create window
    let window = video_subsystem
        .window("Smart Road Traffic Simulation", 1000, 1000)
        .position_centered()
        .opengl()
        .build()
        .map_err(|e| e.to_string())?;

    let mut canvas = window.into_canvas().build().map_err(|e| e.to_string())?;

    // Load textures
    let texture_creator = canvas.texture_creator();
    let bg_texture = texture_creator.load_texture("assets/road-layout.png")?;
    let car_texture = texture_creator.load_texture("assets/car.png")?;
    
    // Create car manager
    let mut car_manager = CarManager::new(&car_texture);

    // Debug toggles
    let mut show_grid = false;

    // Timing
    let mut last_frame = std::time::Instant::now();
    let mut event_pump = sdl_context.event_pump()?;

    // Main game loop
    'running: loop {
        // Handle events
        for event in event_pump.poll_iter() {
            match event {
                Event::Quit { .. }
                | Event::KeyDown {
                    keycode: Some(Keycode::Escape),
                    ..
                } => break 'running,
                Event::KeyDown { keycode: Some(key), .. } => {
                    match key {
                        Keycode::Up => car_manager.spawn_car_in_direction(Direction::North),
                        Keycode::Down => car_manager.spawn_car_in_direction(Direction::South),
                        Keycode::Left => car_manager.spawn_car_in_direction(Direction::West),
                        Keycode::Right => car_manager.spawn_car_in_direction(Direction::East),
                        Keycode::R => car_manager.spawn_car_random(),
                        Keycode::G => show_grid = !show_grid,
                        Keycode::H => car_manager.toggle_hitboxes(),
                        _ => {}
                    }
                }
                _ => {}
            }
        }

        // Update timing
        let dt = last_frame.elapsed().as_secs_f32();
        last_frame = std::time::Instant::now();

        // Update all cars
        car_manager.update_all(dt);

        // Render
        canvas.clear();
        canvas.copy(&bg_texture, None, None)?;
        car_manager.render_all(&mut canvas)?;
        car_manager.draw_collision_indicators(&mut canvas)?;
        
        if show_grid {
            draw_grid(&mut canvas)?;
        }
        
        canvas.present();
        ::std::thread::sleep(Duration::from_millis(16));
    }

    // Print stats to terminal when program closes
    let (collisions, near_misses, active_cars, total_spawned) = car_manager.get_stats();
    let (min_speed, max_speed, avg_speed) = car_manager.get_speed_stats();
    let (min_crossing_time, max_crossing_time) = car_manager.get_crossing_time_stats();
    
    println!("\n=== Simulation Statistics ===");
    println!("Collisions: {}", collisions);
    println!("Near Misses: {}", near_misses);
    println!("Active Cars: {}", active_cars);
    println!("Total Spawned: {}", total_spawned);
    println!("Min Speed: {:.1} px/s", min_speed);
    println!("Max Speed: {:.1} px/s", max_speed);
    println!("Avg Speed: {:.1} px/s", avg_speed);
    println!("Min Crossing Time: {:.2}s", min_crossing_time);
    println!("Max Crossing Time: {:.2}s", max_crossing_time);
    println!("===========================\n");

    Ok(())
}
