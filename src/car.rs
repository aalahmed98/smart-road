// Car entity with movement and collision tracking

use crate::collision::Hitbox;
use crate::path::Path;
use crate::speed_controller::SpeedController;
use crate::types::{CollisionStatus, WarningState, NEAR_MISS_RADIUS};

#[derive(Debug)]
pub struct Car {
    pub id: u32,              
    pub pos: (f32, f32),      
    pub path: Path,
    pub speed_controller: SpeedController, 
    pub active: bool,
    pub s_now: f32,
    pub s_target: f32,    // path distance
    pub t_target: f32,    // absolute time you want to be at s_target 
    pub kp: f32,          // to control speed increase/decrease (for smooth changes in speed)
    pub near_miss_count: u32,
    pub collision_count: u32,
    pub is_colliding: bool,
    pub is_near_miss: bool,
    pub is_yielding: bool,
    pub conflict_distance: f32, // Distance to conflict zone
    pub base_speed: f32, //speed before yielding
    pub intersection_entry_time: f32, // When car entered intersection
    pub warning_state: WarningState, // Current warning state based on distance
}

impl Car {
    pub fn new(id: u32, start_pos: (f32, f32), path: Path, initial_speed: f32) -> Self {
        Self {
            id,
            pos: start_pos,
            path,
            speed_controller: SpeedController::new(initial_speed),
            active: true,
            s_now: 0.0, 
            s_target: 150.0,
            t_target: 5.0,    
            kp: 0.8,          // Tune this between 0.5-1.2
            near_miss_count: 0,
            collision_count: 0,
            is_colliding: false,
            is_near_miss: false,
            is_yielding: false,
            conflict_distance: f32::INFINITY,
            base_speed: initial_speed,
            intersection_entry_time: 0.0,
            warning_state: WarningState::None,
        }
    }
    
    pub fn update(&mut self, dt: f32) {
        if !self.active || self.path.is_complete() {
            return;
        }
        
        if let Some(target) = self.path.get_current_target() {
            let dx = target.x - self.pos.0;
            let dy = target.y - self.pos.1;
            let distance = (dx * dx + dy * dy).sqrt();
            
            if distance < 5.0 { // Close enough to waypoint
                if !self.path.advance_to_next() {
                    self.active = false; // Path completed
                    return;
                }
            } else {
                // Use the new yielding speed controller based on warning state
                self.speed_controller.update_with_yield(dt, self.warning_state);
                let move_distance = self.speed_controller.get_speed() * dt;
                let move_ratio = (move_distance / distance).min(1.0);
                
                let distance_moved = move_ratio * distance;
                self.s_now += distance_moved;

                self.pos.0 += dx * move_ratio;
                self.pos.1 += dy * move_ratio;
            }
            
            // Time-to-target controller
            let ds = (self.s_target - self.s_now).max(0.001); // Remaining distance
            let current_speed = self.speed_controller.get_speed();
            let t_pred = ds / current_speed.max(0.001); // Predicted arrival time
            let e = t_pred - self.t_target; // Timing error (positive = late, negative = early)

            let v_adjustment = -self.kp * e;
            let new_v_target = self.speed_controller.v_target + v_adjustment;
            self.speed_controller.v_target = new_v_target.max(self.speed_controller.v_min).min(self.speed_controller.v_max);
            
            // Roll target forward when reached
            if self.s_now >= self.s_target {
                self.s_target += 150.0; // Move target 150 pixels ahead
                self.t_target += 150.0 / 150.0; // Adjust time based on nominal speed
            }
        }
    }
    
    pub fn get_collision_hitbox(&self) -> Hitbox {
        let rotation = self.get_rotation();
        Hitbox::from_car_position(self.pos, rotation)
    }
    
    pub fn get_radar_hitbox(&self) -> Hitbox {
        let rotation = self.get_rotation();
        Hitbox::from_car_radar(self.pos, rotation)
    }
    
    fn get_rotation(&self) -> f32 {
        if let Some(target) = self.path.get_current_target() {
            let dx = target.x - self.pos.0;
            let dy = target.y - self.pos.1;
            let distance = (dx * dx + dy * dy).sqrt();
            
            if distance > 0.0 {
                let direction = (dx / distance, dy / distance);
                
                // Match the exact car rendering logic, but in radians
                if direction.0 > 0.0 && direction.1.abs() < 0.5 {
                    // Moving right (East) - car faces right
                    std::f32::consts::PI / 2.0  // 90 degrees
                } else if direction.0 < 0.0 && direction.1.abs() < 0.5 {
                    // Moving left (West) - car faces left
                    3.0 * std::f32::consts::PI / 2.0  // 270 degrees
                } else if direction.1 > 0.0 && direction.0.abs() < 0.5 {
                    // Moving down (South) - car faces down
                    0.0  // 0 degrees
                } else if direction.1 < 0.0 && direction.0.abs() < 0.5 {
                    // Moving up (North) - car faces up
                    std::f32::consts::PI  // 180 degrees
                } else {
                    // Diagonal movement - use calculated angle
                    dy.atan2(dx)
                }
            } else {
                0.0
            }
        } else {
            0.0  // Default to no rotation
        }
    }
    
    pub fn check_collision(car1: &Car, car2: &Car) -> CollisionStatus {
        // Don't check collision with self
        if car1.id == car2.id {
            return CollisionStatus::None;
        }
    
        // Only check active cars
        if !car1.active || !car2.active {
            return CollisionStatus::None;
        }

        // Check if both cars are within the intersection area
        // Intersection box: (325, 360) to (675, 700)
        let intersection_x_min = 325.0;
        let intersection_x_max = 675.0;
        let intersection_y_min = 360.0;
        let intersection_y_max = 700.0;
        
        let car1_in_intersection = car1.pos.0 >= intersection_x_min && car1.pos.0 <= intersection_x_max &&
                                  car1.pos.1 >= intersection_y_min && car1.pos.1 <= intersection_y_max;
        
        let car2_in_intersection = car2.pos.0 >= intersection_x_min && car2.pos.0 <= intersection_x_max &&
                                  car2.pos.1 >= intersection_y_min && car2.pos.1 <= intersection_y_max;
        
        // Only check collisions if both cars are in the intersection
        if !car1_in_intersection || !car2_in_intersection {
            return CollisionStatus::None;
        }

        let dx = car1.pos.0 - car2.pos.0;
        let dy = car1.pos.1 - car2.pos.1;
        let distance = (dx * dx + dy * dy).sqrt();

        // Check thresholds
        if distance < 30.0 {  // Collision radius
            CollisionStatus::Collision
        } else if distance < NEAR_MISS_RADIUS {
            CollisionStatus::NearMiss
        } else {
            CollisionStatus::None
        }
    }
}

