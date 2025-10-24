// Rendering functions for cars, hitboxes, and debug overlays

use sdl2::pixels::Color;
use sdl2::rect::Rect;
use sdl2::render::Canvas;
use sdl2::video::Window;

use crate::car_manager::CarManager;
use crate::collision::Hitbox;
use crate::types::{WarningState, CAR_WIDTH, CAR_HEIGHT};

impl<'a> CarManager<'a> {
    pub fn render_all(&self, canvas: &mut Canvas<Window>) -> Result<(), String> {
        for car in &self.cars {
            if car.active {
                // Calculate direction vector
                let direction = if let Some(target) = car.path.get_current_target() {
                    let dx = target.x - car.pos.0;
                    let dy = target.y - car.pos.1;
                    let distance = (dx * dx + dy * dy).sqrt();
                    if distance > 0.0 {
                        (dx / distance, dy / distance)
                    } else {
                        (1.0, 0.0)
                    }
                } else {
                    (1.0, 0.0)
                };
                
                // Calculate angle based on direction to make car face forward
                let angle = if direction.0 > 0.0 && direction.1.abs() < 0.5 {
                    90.0
                } else if direction.0 < 0.0 && direction.1.abs() < 0.5 {
                    270.0
                } else if direction.1 > 0.0 && direction.0.abs() < 0.5 {
                    0.0
                } else if direction.1 < 0.0 && direction.0.abs() < 0.5 {
                    180.0
                } else {
                    direction.1.atan2(direction.0) * 180.0 / std::f32::consts::PI
                };
                
                // Flip y-axis for rendering
                let flipped_y = 1000.0 - car.pos.1;
                
                // Create destination rectangle
                let dest_rect = Rect::new(
                    (car.pos.0 - CAR_WIDTH / 2.0) as i32,
                    (flipped_y - CAR_HEIGHT / 2.0) as i32,
                    CAR_WIDTH as u32,
                    CAR_HEIGHT as u32
                );
                
                // Copy with rotation
                canvas.copy_ex(
                    self.car_texture,
                    None,
                    dest_rect,
                    angle as f64,
                    None,
                    false,
                    false
                )?;
            }
        }
        Ok(())
    }

    pub fn draw_collision_indicators(&self, canvas: &mut Canvas<Window>) -> Result<(), String> {
        if self.show_hitboxes {
            self.draw_hitboxes(canvas)?;
        }
        Ok(())
    }
    
    fn draw_hitboxes(&self, canvas: &mut Canvas<Window>) -> Result<(), String> {
        for car in &self.cars {
            if car.active {
                // Calculate car's rotation angle
                let rotation = if let Some(target) = car.path.get_current_target() {
                    let dx = target.x - car.pos.0;
                    let dy = target.y - car.pos.1;
                    let distance = (dx * dx + dy * dy).sqrt();
                    
                    if distance > 0.0 {
                        let direction = (dx / distance, dy / distance);
                        
                        if direction.0 > 0.0 && direction.1.abs() < 0.5 {
                            std::f32::consts::PI / 2.0
                        } else if direction.0 < 0.0 && direction.1.abs() < 0.5 {
                            3.0 * std::f32::consts::PI / 2.0
                        } else if direction.1 > 0.0 && direction.0.abs() < 0.5 {
                            0.0
                        } else if direction.1 < 0.0 && direction.0.abs() < 0.5 {
                            std::f32::consts::PI
                        } else {
                            dy.atan2(dx)
                        }
                    } else {
                        0.0
                    }
                } else {
                    0.0
                };
                
                // Create hitbox (50% bigger than car)
                let hitbox = Hitbox {
                    center: car.pos,
                    width: CAR_WIDTH * 1.5,
                    height: CAR_HEIGHT * 1.5,
                    rotation,
                };
                
                // Determine hitbox color based on car status
                let color = if car.is_colliding {
                    Color::RGBA(255, 0, 0, 200)
                } else if car.is_near_miss {
                    Color::RGBA(255, 255, 0, 200)
                } else if car.warning_state == WarningState::Red {
                    Color::RGBA(255, 0, 0, 200)
                } else if car.warning_state == WarningState::Green {
                    Color::RGBA(0, 255, 0, 200)
                } else if car.is_yielding {
                    Color::RGBA(255, 165, 0, 200)
                } else {
                    Color::RGBA(255, 255, 255, 200)
                };
                
                self.draw_rotated_rectangle(canvas, &hitbox, color)?;
            }
        }
        Ok(())
    }
    
    fn draw_rotated_rectangle(&self, canvas: &mut Canvas<Window>, hitbox: &Hitbox, color: Color) -> Result<(), String> {
        canvas.set_draw_color(color);
        
        // Get the four corners of the rotated rectangle
        let corners = hitbox.get_corners();
        let flipped_corners: Vec<(i32, i32)> = corners.iter()
            .map(|(x, y)| (*x as i32, (1000.0 - y) as i32))
            .collect();
        
        // Draw the rectangle as lines connecting the corners
        for i in 0..4 {
            let start = flipped_corners[i];
            let end = flipped_corners[(i + 1) % 4];
            canvas.draw_line(
                sdl2::rect::Point::new(start.0, start.1),
                sdl2::rect::Point::new(end.0, end.1)
            )?;
        }
        
        Ok(())
    }
    
    pub fn draw_intersection_markers(&self, canvas: &mut Canvas<Window>) -> Result<(), String> {
        // Draw red dots to mark intersection area corners
        canvas.set_draw_color(Color::RGBA(255, 0, 0, 255));
        
        let (x_min, y_min, x_max, y_max) = self.radar_system.intersection_bounds;
        self.draw_red_dot(canvas, x_min, y_min)?;
        self.draw_red_dot(canvas, x_max, y_min)?;
        self.draw_red_dot(canvas, x_min, y_max)?;
        self.draw_red_dot(canvas, x_max, y_max)?;
        
        Ok(())
    }
    
    fn draw_red_dot(&self, canvas: &mut Canvas<Window>, x: f32, y: f32) -> Result<(), String> {
        // Flip y-coordinate for rendering
        let flipped_y = 1000.0 - y;
        
        // Draw a bigger circle around the point to make it more visible
        for i in -10..=10 {
            for j in -10..=10 {
                if i*i + j*j <= 100 {
                    canvas.draw_point(sdl2::rect::Point::new((x as i32) + i, (flipped_y as i32) + j))?;
                }
            }
        }
        
        Ok(())
    }
}

// Simple grid overlay function
pub fn draw_grid(canvas: &mut Canvas<Window>) -> Result<(), String> {
    canvas.set_draw_color(Color::RGBA(255, 255, 255, 100));
    
    // Draw 10x10 grid
    for i in 0..=10 {
        let pos = (i * 100) as i32;
        canvas.draw_line(sdl2::rect::Point::new(pos, 0), sdl2::rect::Point::new(pos, 1000))?;
        canvas.draw_line(sdl2::rect::Point::new(0, pos), sdl2::rect::Point::new(1000, pos))?;
    }
    
    Ok(())
}

