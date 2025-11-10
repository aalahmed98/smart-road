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
            self.draw_stats(canvas)?;
        }
        Ok(())
    }
    
    fn draw_stats(&self, canvas: &mut Canvas<Window>) -> Result<(), String> {
        let (collisions, near_misses, active_cars, total_spawned) = self.get_stats();
        
        // Set text color
        canvas.set_draw_color(Color::RGBA(255, 255, 255, 255));
        
        // Get speed statistics
        let (min_speed, max_speed, avg_speed) = self.get_speed_stats();
        
        // Draw background rectangle for stats
        let stats_rect = Rect::new(10, 10, 300, 160);
        canvas.set_draw_color(Color::RGBA(0, 0, 0, 150));
        canvas.fill_rect(stats_rect)?;
        
        // Draw border
        canvas.set_draw_color(Color::RGBA(255, 255, 255, 255));
        canvas.draw_rect(stats_rect)?;
        
        // Draw stats text
        self.draw_text(canvas, 20, 25, &format!("Collisions: {}", collisions))?;
        self.draw_text(canvas, 20, 45, &format!("Near Misses: {}", near_misses))?;
        self.draw_text(canvas, 20, 65, &format!("Active Cars: {}", active_cars))?;
        self.draw_text(canvas, 20, 85, &format!("Total Spawned: {}", total_spawned))?;
        
        // Draw speed statistics
        self.draw_text(canvas, 20, 105, &format!("Min Speed: {:.1} px/s", min_speed))?;
        self.draw_text(canvas, 20, 125, &format!("Max Speed: {:.1} px/s", max_speed))?;
        self.draw_text(canvas, 20, 145, &format!("Avg Speed: {:.1} px/s", avg_speed))?;
        
        Ok(())
    }
    
    fn draw_text(&self, canvas: &mut Canvas<Window>, x: i32, y: i32, text: &str) -> Result<(), String> {
        // Simple pixel-based text rendering
        // This is a basic implementation - in a real project you'd use TTF fonts
        let mut char_x = x;
        for ch in text.chars() {
            self.draw_char(canvas, char_x, y, ch)?;
            char_x += 8; // Character width
        }
        Ok(())
    }
    
    fn draw_char(&self, canvas: &mut Canvas<Window>, x: i32, y: i32, ch: char) -> Result<(), String> {
        // Simple 8x8 pixel font for basic characters
        let pixels = match ch {
            '0' => [0x3C, 0x66, 0x6E, 0x76, 0x66, 0x66, 0x3C, 0x00],
            '1' => [0x18, 0x38, 0x18, 0x18, 0x18, 0x18, 0x7E, 0x00],
            '2' => [0x3C, 0x66, 0x06, 0x0C, 0x18, 0x30, 0x7E, 0x00],
            '3' => [0x3C, 0x66, 0x06, 0x1C, 0x06, 0x66, 0x3C, 0x00],
            '4' => [0x06, 0x0E, 0x1E, 0x66, 0x7F, 0x06, 0x06, 0x00],
            '5' => [0x7E, 0x60, 0x7C, 0x06, 0x06, 0x66, 0x3C, 0x00],
            '6' => [0x3C, 0x66, 0x60, 0x7C, 0x66, 0x66, 0x3C, 0x00],
            '7' => [0x7E, 0x06, 0x0C, 0x18, 0x30, 0x30, 0x30, 0x00],
            '8' => [0x3C, 0x66, 0x66, 0x3C, 0x66, 0x66, 0x3C, 0x00],
            '9' => [0x3C, 0x66, 0x66, 0x3E, 0x06, 0x66, 0x3C, 0x00],
            'A' => [0x3C, 0x66, 0x66, 0x7E, 0x66, 0x66, 0x66, 0x00],
            'B' => [0x7C, 0x66, 0x66, 0x7C, 0x66, 0x66, 0x7C, 0x00],
            'C' => [0x3C, 0x66, 0x60, 0x60, 0x60, 0x66, 0x3C, 0x00],
            'D' => [0x78, 0x6C, 0x66, 0x66, 0x66, 0x6C, 0x78, 0x00],
            'E' => [0x7E, 0x60, 0x60, 0x7C, 0x60, 0x60, 0x7E, 0x00],
            'F' => [0x7E, 0x60, 0x60, 0x7C, 0x60, 0x60, 0x60, 0x00],
            'G' => [0x3C, 0x66, 0x60, 0x6E, 0x66, 0x66, 0x3C, 0x00],
            'H' => [0x66, 0x66, 0x66, 0x7E, 0x66, 0x66, 0x66, 0x00],
            'I' => [0x3C, 0x18, 0x18, 0x18, 0x18, 0x18, 0x3C, 0x00],
            'L' => [0x60, 0x60, 0x60, 0x60, 0x60, 0x60, 0x7E, 0x00],
            'M' => [0x63, 0x77, 0x7F, 0x6B, 0x63, 0x63, 0x63, 0x00],
            'N' => [0x66, 0x76, 0x7E, 0x7E, 0x6E, 0x66, 0x66, 0x00],
            'O' => [0x3C, 0x66, 0x66, 0x66, 0x66, 0x66, 0x3C, 0x00],
            'P' => [0x7C, 0x66, 0x66, 0x7C, 0x60, 0x60, 0x60, 0x00],
            'R' => [0x7C, 0x66, 0x66, 0x7C, 0x6C, 0x66, 0x66, 0x00],
            'S' => [0x3C, 0x66, 0x60, 0x3C, 0x06, 0x66, 0x3C, 0x00],
            'T' => [0x7E, 0x18, 0x18, 0x18, 0x18, 0x18, 0x18, 0x00],
            'U' => [0x66, 0x66, 0x66, 0x66, 0x66, 0x66, 0x3C, 0x00],
            'V' => [0x66, 0x66, 0x66, 0x66, 0x66, 0x3C, 0x18, 0x00],
            'W' => [0x63, 0x63, 0x63, 0x6B, 0x7F, 0x77, 0x63, 0x00],
            'Y' => [0x66, 0x66, 0x66, 0x3C, 0x18, 0x18, 0x18, 0x00],
            'Z' => [0x7E, 0x06, 0x0C, 0x18, 0x30, 0x60, 0x7E, 0x00],
            'a' => [0x00, 0x00, 0x3C, 0x06, 0x3E, 0x66, 0x3E, 0x00],
            'c' => [0x00, 0x00, 0x3C, 0x66, 0x60, 0x66, 0x3C, 0x00],
            'd' => [0x00, 0x00, 0x1E, 0x36, 0x66, 0x66, 0x3E, 0x00],
            'e' => [0x00, 0x00, 0x3C, 0x66, 0x7E, 0x60, 0x3C, 0x00],
            'g' => [0x00, 0x00, 0x3E, 0x66, 0x66, 0x3E, 0x06, 0x3C],
            'h' => [0x60, 0x60, 0x7C, 0x66, 0x66, 0x66, 0x66, 0x00],
            'i' => [0x18, 0x00, 0x38, 0x18, 0x18, 0x18, 0x3C, 0x00],
            'l' => [0x38, 0x18, 0x18, 0x18, 0x18, 0x18, 0x3C, 0x00],
            'n' => [0x00, 0x00, 0x7C, 0x66, 0x66, 0x66, 0x66, 0x00],
            'o' => [0x00, 0x00, 0x3C, 0x66, 0x66, 0x66, 0x3C, 0x00],
            'p' => [0x00, 0x00, 0x7C, 0x66, 0x66, 0x7C, 0x60, 0x60],
            'r' => [0x00, 0x00, 0x7C, 0x66, 0x60, 0x60, 0x60, 0x00],
            's' => [0x00, 0x00, 0x3E, 0x60, 0x3C, 0x06, 0x7C, 0x00],
            't' => [0x30, 0x30, 0x7C, 0x30, 0x30, 0x30, 0x1C, 0x00],
            'u' => [0x00, 0x00, 0x66, 0x66, 0x66, 0x66, 0x3E, 0x00],
            'v' => [0x00, 0x00, 0x66, 0x66, 0x66, 0x3C, 0x18, 0x00],
            'x' => [0x00, 0x00, 0x63, 0x36, 0x1C, 0x36, 0x63, 0x00],
            ' ' => [0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00],
            ':' => [0x00, 0x00, 0x18, 0x00, 0x00, 0x18, 0x00, 0x00],
            '/' => [0x00, 0x03, 0x06, 0x0C, 0x18, 0x30, 0x60, 0x00],
            '.' => [0x00, 0x00, 0x00, 0x00, 0x00, 0x18, 0x18, 0x00],
            _ => [0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00],
        };
        
        for row in 0..8 {
            for col in 0..8 {
                if (pixels[row] >> (7 - col)) & 1 != 0 {
                    canvas.draw_point(sdl2::rect::Point::new(x + col as i32, y + row as i32))?;
                }
            }
        }
        Ok(())
    }
    
    fn draw_hitboxes(&self, canvas: &mut Canvas<Window>) -> Result<(), String> {
        for car in &self.cars {
            if car.active {
                // Draw collision hitbox
                let collision_hitbox = car.get_collision_hitbox();
                let collision_color = if car.is_colliding {
                    Color::RGBA(255, 0, 0, 255)  // Red for collision
                } else if car.is_near_miss {
                    Color::RGBA(255, 255, 0, 255)  // Yellow for near-miss
                } else {
                    Color::RGBA(100, 100, 100, 150)  // Gray for normal collision hitbox
                };
                self.draw_rotated_rectangle(canvas, &collision_hitbox, collision_color)?;
                
                // Draw radar hitbox
                let radar_hitbox = car.get_radar_hitbox();
                let radar_color = if car.emergency_brake_active {
                    Color::RGBA(255, 0, 255, 150)  // Magenta for emergency brake
                } else if car.warning_state == WarningState::Red {
                    Color::RGBA(255, 0, 0, 100)  // Red warning
                } else if car.warning_state == WarningState::Green {
                    Color::RGBA(0, 255, 0, 100)  // Green warning
                } else if car.is_yielding {
                    Color::RGBA(255, 165, 0, 100)  // Orange for yielding
                } else if car.is_in_intersection() {
                    Color::RGBA(255, 255, 0, 100)  // Yellow for intersection
                } else {
                    Color::RGBA(0, 0, 255, 80)  // Blue for normal radar
                };
                self.draw_rotated_rectangle(canvas, &radar_hitbox, radar_color)?;
                
                // Draw DWA speed candidate
                if self.show_dwa_debug {
                    if let Some(ref candidate) = car.best_speed_candidate {
                        // Draw speed indicator
                        let speed_scale = 0.02;
                        let radius = (candidate.speed * speed_scale).max(2.0).min(8.0);
                        
                        // Color based on score
                        let score_color = if candidate.score > 0.8 {
                            Color::RGBA(0, 255, 0, 200)
                        } else if candidate.score > 0.5 {
                            Color::RGBA(255, 255, 0, 200)
                        } else {
                            Color::RGBA(255, 0, 0, 200)
                        };
                        
                        // Draw speed indicator circle
                        canvas.set_draw_color(score_color);
                        self.draw_filled_circle(canvas, 
                            car.pos.0 as i32, 
                            car.pos.1 as i32, 
                            radius as i32
                        )?;
                    }
                }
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
    
    // Draw a filled circle using a simple approximation
    fn draw_filled_circle(&self, canvas: &mut Canvas<Window>, center_x: i32, center_y: i32, radius: i32) -> Result<(), String> {
        for x in (center_x - radius)..=(center_x + radius) {
            for y in (center_y - radius)..=(center_y + radius) {
                let dx = x - center_x;
                let dy = y - center_y;
                if dx * dx + dy * dy <= radius * radius {
                    canvas.draw_point(sdl2::rect::Point::new(x, y))?;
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

