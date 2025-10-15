extern crate sdl2;

use sdl2::event::Event;
use sdl2::keyboard::Keycode;
use std::time::Duration;
use sdl2::image::LoadTexture;
use sdl2::rect::Rect;

pub fn main() -> Result<(), String> {
    let sdl_context = sdl2::init()?;
    let video_subsystem = sdl_context.video()?;

    let window = video_subsystem
        .window("rust-sdl2 demo: Video", 800, 600)
        .position_centered()
        .opengl()
        .build()
        .map_err(|e| e.to_string())?;

    let mut canvas = window.into_canvas().build().map_err(|e| e.to_string())?;

    //add background here

    let texture_creator = canvas.texture_creator();
    let bg_texture = texture_creator.load_texture("assets/road-layout.png")?;
    
    //temporarly position car anywhere
    let car_texture = texture_creator.load_texture("assets/car.jpg")?;
    let mut x = 400.0;
    let mut y = 400.0;

    let speed = 200.0; // pixels per second

    let mut last_frame = std::time::Instant::now();


    let mut event_pump = sdl_context.event_pump()?;

    'running: loop {
        for event in event_pump.poll_iter() {
            match event {
                Event::Quit { .. }
                | Event::KeyDown {
                    keycode: Some(Keycode::Escape),
                    ..
                } => break 'running,
                _ => {}
            }
        }

         // --- Timing ---
         let dt = last_frame.elapsed().as_secs_f32();
         last_frame = std::time::Instant::now();
 
         // --- Movement example (smooth) ---
         let keyboard_state = event_pump.keyboard_state();
         if keyboard_state.is_scancode_pressed(sdl2::keyboard::Scancode::Up) {
             y -= speed * dt;
         }
         if keyboard_state.is_scancode_pressed(sdl2::keyboard::Scancode::Down) {
             y += speed * dt;
         }
         if keyboard_state.is_scancode_pressed(sdl2::keyboard::Scancode::Left) {
             x -= speed * dt;
         }
         if keyboard_state.is_scancode_pressed(sdl2::keyboard::Scancode::Right) {
             x += speed * dt;
         }
 

        canvas.clear();
        canvas.copy(&bg_texture, None, None)?;
        canvas.copy(&car_texture, None, Rect::new(x as i32, y as i32, 50, 100))?; // draw car
        canvas.present();
        ::std::thread::sleep(Duration::from_millis(16));

    }

    Ok(())
}