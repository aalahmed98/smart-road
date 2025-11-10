// Car entity with movement and collision tracking

use crate::collision::Hitbox;
use crate::path::Path;
use crate::speed_controller::SpeedController;
use crate::types::{CollisionStatus, WarningState, NEAR_MISS_RADIUS, DynamicWindow, SpeedCandidate};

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
    pub rvo_velocity: (f32, f32), // RVO-calculated velocity
    pub avoidance_vectors: Vec<(f32, f32)>, // Individual avoidance vectors from other cars
    pub emergency_brake_active: bool,
    pub time_to_collision: f32,
    pub emergency_brake_threshold: f32,
    pub is_stopped_car_ahead: bool, // Track if emergency brake is for a stopped car
    pub priority: u32,
    pub dynamic_window: DynamicWindow,
    pub best_speed_candidate: Option<SpeedCandidate>, // Best speed found by DWA
    pub has_passed_intersection: bool, // True if car has completely passed through the intersection
    pub distance_traveled: f32, // Track total distance traveled to detect stuck cars
    pub has_priority_boost: bool, // True if car is active priority with clear path (30% speed boost)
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
            rvo_velocity: (0.0, 0.0),
            avoidance_vectors: Vec::new(),
            emergency_brake_active: false,
            time_to_collision: f32::INFINITY,
            emergency_brake_threshold: 1.0,
            is_stopped_car_ahead: false,
            priority: id,
            dynamic_window: DynamicWindow::new(),
            best_speed_candidate: None,
            has_passed_intersection: false,
            distance_traveled: 0.0,
            has_priority_boost: false,
        }
    }
    
    pub fn update(&mut self, dt: f32) {
        if !self.active || self.path.is_complete() {
            // if !self.active {
            //     println!("DEBUG Car {}: Not active", self.id);
            // }
            // if self.path.is_complete() {
            //     println!("DEBUG Car {}: Path complete", self.id);
            // }
            return;
        }
        
        if let Some(target) = self.path.get_current_target() {
            let dx = target.x - self.pos.0;
            let dy = target.y - self.pos.1;
            let distance = (dx * dx + dy * dy).sqrt();
            
            // static mut DEBUG_COUNTER: u32 = 0;
            // unsafe {
            //     DEBUG_COUNTER += 1;
            //     if DEBUG_COUNTER % 300 == 0 {
            //         println!("DEBUG Car {}: update() called - pos=({:.1}, {:.1}), target=({:.1}, {:.1}), dist={:.1}, speed={:.1}",
            //             self.id, self.pos.0, self.pos.1, target.x, target.y, distance, self.speed_controller.get_speed());
            //     }
            // }
            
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
                self.distance_traveled += distance_moved;

                self.pos.0 += dx * move_ratio;
                self.pos.1 += dy * move_ratio;
            }
            
            // Time-to-target controller
            let ds = (self.s_target - self.s_now).max(0.001); // Remaining distance
            let current_speed = self.speed_controller.get_speed();
            let t_pred = ds / current_speed.max(0.001);
            let e = t_pred - self.t_target;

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
    
    // New RVO-based update method
    pub fn update_with_rvo(&mut self, dt: f32, nearby_cars: &[&Car]) {
        if !self.active || self.path.is_complete() {
            return;
        }
        
        // Calculate RVO velocity
        let rvo_velocity = self.calculate_rvo_velocity(nearby_cars, dt);
        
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
                // Use RVO velocity instead of simple path following
                let rvo_speed = (rvo_velocity.0 * rvo_velocity.0 + rvo_velocity.1 * rvo_velocity.1).sqrt();
                
                // Update speed controller to match RVO speed
                self.speed_controller.v_target = rvo_speed.max(self.speed_controller.v_min).min(self.speed_controller.v_max);
                self.speed_controller.update(dt);
                
                let move_distance = self.speed_controller.get_speed() * dt;
                let move_ratio = (move_distance / distance).min(1.0);
                
                let distance_moved = move_ratio * distance;
                self.s_now += distance_moved;

                self.pos.0 += dx * move_ratio;
                self.pos.1 += dy * move_ratio;
            }
            
            // Time-to-target controller
            let ds = (self.s_target - self.s_now).max(0.001);
            let current_speed = self.speed_controller.get_speed();
            let t_pred = ds / current_speed.max(0.001);
            let e = t_pred - self.t_target;

            let v_adjustment = -self.kp * e;
            let new_v_target = self.speed_controller.v_target + v_adjustment;
            self.speed_controller.v_target = new_v_target.max(self.speed_controller.v_min).min(self.speed_controller.v_max);
            
            if self.s_now >= self.s_target {
                self.s_target += 150.0;
                self.t_target += 150.0 / 150.0;
            }
        }
    }
    
    pub fn get_collision_hitbox(&self) -> Hitbox {
        let rotation = self.get_rotation();
        Hitbox::from_car_position(self.pos, rotation)
    }
    
    pub fn get_radar_hitbox(&self) -> Hitbox {
        let rotation = self.get_rotation();
        // Use 2x width if in intersection, 1.5x otherwise
        if self.is_in_intersection() {
            Hitbox::from_car_radar_intersection(self.pos, rotation)
        } else {
            Hitbox::from_car_radar(self.pos, rotation)
        }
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
                    std::f32::consts::PI / 2.0
                } else if direction.0 < 0.0 && direction.1.abs() < 0.5 {
                    // Moving left (West) - car faces left
                    3.0 * std::f32::consts::PI / 2.0
                } else if direction.1 > 0.0 && direction.0.abs() < 0.5 {
                    // Moving down (South) - car faces down
                    0.0
                } else if direction.1 < 0.0 && direction.0.abs() < 0.5 {
                    // Moving up (North) - car faces up
                    std::f32::consts::PI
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
    
    // RVO (Reciprocal Velocity Obstacles) Methods
    pub fn calculate_rvo_velocity(&mut self, nearby_cars: &[&Car], dt: f32) -> (f32, f32) {
        // Clear previous avoidance vectors
        self.avoidance_vectors.clear();
        
        // Start with preferred velocity
        let preferred_velocity = self.calculate_preferred_velocity();
        let mut rvo_velocity = preferred_velocity;
        
        // Apply avoidance for each nearby car
        for other_car in nearby_cars {
            if other_car.id != self.id && self.distance_to_car(other_car) < 200.0 {
                let avoidance_vector = self.calculate_avoidance_vector(other_car, dt);
                self.avoidance_vectors.push(avoidance_vector);
                
                // Apply 50% of the avoidance
                rvo_velocity.0 += avoidance_vector.0 * 0.5;
                rvo_velocity.1 += avoidance_vector.1 * 0.5;
            }
        }
        
        // Store the calculated RVO velocity
        self.rvo_velocity = rvo_velocity;
        rvo_velocity
    }
    
    fn calculate_preferred_velocity(&self) -> (f32, f32) {
        
        if let Some(target) = self.path.get_current_target() {
            let dx = target.x - self.pos.0;
            let dy = target.y - self.pos.1;
            let distance = (dx * dx + dy * dy).sqrt();
            
            if distance > 0.0 {
                let speed = self.speed_controller.get_speed();
                (dx / distance * speed, dy / distance * speed)
            } else {
                (0.0, 0.0)
            }
        } else {
            (0.0, 0.0)
        }
    }
    
    fn calculate_avoidance_vector(&self, other_car: &Car, _dt: f32) -> (f32, f32) {
        // Calculate vector from this car to other car
        let to_other = (other_car.pos.0 - self.pos.0, other_car.pos.1 - self.pos.1);
        let distance = (to_other.0 * to_other.0 + to_other.1 * to_other.1).sqrt();
        
        if distance < 0.1 {
            return (0.0, 0.0); // Avoid division by zero
        }
        
        // Calculate relative velocity
        let relative_velocity = (
            self.speed_controller.get_speed() - other_car.speed_controller.get_speed(),
            0.0 // Simplified - we'll improve this later
        );
        
        // Calculate time to collision
        let time_to_collision = if relative_velocity.0.abs() > 0.1 {
            distance / relative_velocity.0.abs()
        } else {
            f32::INFINITY
        };
        
        // Calculate avoidance strength
        let avoidance_strength = if time_to_collision < 2.0 {
            (100.0 / distance).min(50.0) // Strong avoidance when close
        } else {
            (50.0 / distance).min(20.0) // Gentle avoidance when far
        };
        
        // Choose perpendicular direction
        let normalized = (to_other.0 / distance, to_other.1 / distance);
        let perpendicular = if self.should_avoid_left(other_car) {
            (-normalized.1, normalized.0)  // Left
        } else {
            (normalized.1, -normalized.0)  // Right
        };
        
        (perpendicular.0 * avoidance_strength, perpendicular.1 * avoidance_strength)
    }
    
    fn should_avoid_left(&self, other_car: &Car) -> bool {
        // Simple heuristic: avoid left if other car is to our right
        let to_other = (other_car.pos.0 - self.pos.0, other_car.pos.1 - self.pos.1);
        
        // Use car's current direction to determine left/right
        if let Some(target) = self.path.get_current_target() {
            let dx = target.x - self.pos.0;
            let dy = target.y - self.pos.1;
            
            // Cross product to determine if other car is to our right
            let cross_product = dx * to_other.1 - dy * to_other.0;
            cross_product > 0.0 // Positive means other car is to our right, so avoid left
        } else {
            true // Default to avoiding left
        }
    }
    
    fn distance_to_car(&self, other_car: &Car) -> f32 {
        let dx = self.pos.0 - other_car.pos.0;
        let dy = self.pos.1 - other_car.pos.1;
        (dx * dx + dy * dy).sqrt()
    }
    
    // Simplified RVO calculation that works with basic car data
    pub fn calculate_rvo_velocity_simple(&mut self, dt: f32, all_cars_data: &[(u32, (f32, f32), f32, u32)]) -> (f32, f32) {
        // Clear previous avoidance vectors
        self.avoidance_vectors.clear();
        
        // Start with preferred velocity
        let preferred_velocity = self.calculate_preferred_velocity();
        let mut rvo_velocity = preferred_velocity;
        
        // Only apply RVO avoidance if we're inside the intersection
        if self.is_in_intersection() {
        // Apply avoidance for each nearby car inside intersection
        for &(other_id, other_pos, other_speed, other_priority) in all_cars_data {
            if other_id != self.id {
                let distance = self.distance_to_position(other_pos);
                if distance < 150.0 { // Smaller detection radius inside intersection
                    // Only avoid if we have lower priority (yield to higher priority cars)
                    // Lower numeric value means HIGHER priority
                    if other_priority < self.priority {
                        let avoidance_vector = self.calculate_avoidance_vector_simple(other_pos, other_speed, dt);
                        self.avoidance_vectors.push(avoidance_vector);
                        
                        // Apply 50% of the avoidance
                        rvo_velocity.0 += avoidance_vector.0 * 0.5;
                        rvo_velocity.1 += avoidance_vector.1 * 0.5;
                    }
                }
            }
        }
        }
        // If outside intersection, rvo_velocity remains as preferred_velocity
        
        // Store the calculated RVO velocity
        self.rvo_velocity = rvo_velocity;
        rvo_velocity
    }
    
    fn distance_to_position(&self, other_pos: (f32, f32)) -> f32 {
        let dx = self.pos.0 - other_pos.0;
        let dy = self.pos.1 - other_pos.1;
        (dx * dx + dy * dy).sqrt()
    }
    
    // Check if car is inside the intersection area
    pub fn is_in_intersection(&self) -> bool {
        // Define intersection boundaries - MUST match RadarSystem bounds!
        // RadarSystem uses (325.0, 360.0, 675.0, 700.0)
        let intersection_min_x = 325.0;
        let intersection_max_x = 675.0;
        let intersection_min_y = 360.0;
        let intersection_max_y = 700.0;
        
        self.pos.0 >= intersection_min_x && 
        self.pos.0 <= intersection_max_x && 
        self.pos.1 >= intersection_min_y && 
        self.pos.1 <= intersection_max_y
    }

    // Calculate time to collision with nearest car (with priority consideration)
    pub fn calculate_time_to_collision_with_priority(&mut self, other_cars: &[(u32, (f32, f32), f32, u32)]) -> f32 {
        let mut min_time = f32::INFINITY;
        self.is_stopped_car_ahead = false; // Reset the flag
        
        // Get my direction vector from current position to next target
        let my_direction = if let Some(target) = self.path.get_current_target() {
            let dx = target.x - self.pos.0;
            let dy = target.y - self.pos.1;
            let dist = (dx * dx + dy * dy).sqrt();
            if dist > 0.1 {
                (dx / dist, dy / dist)
            } else {
                (0.0, 0.0)
            }
        } else {
            (0.0, 0.0)
        };
        
        for &(other_id, other_pos, other_speed, other_priority) in other_cars {
            if other_id != self.id {
                let distance = self.distance_to_position(other_pos);
                if distance < 150.0 {  // Increased detection range
                    let my_speed = self.speed_controller.get_speed();
                    
                    // Calculate vector from me to other car
                    let dx = other_pos.0 - self.pos.0;
                    let dy = other_pos.1 - self.pos.1;
                    
                    if distance > 0.1 {
                        let to_other = (dx / distance, dy / distance);
                        
                        // Check if I'm heading toward the other car (dot product)
                        let dot = my_direction.0 * to_other.0 + my_direction.1 * to_other.1;
                        
                        // CRITICAL FIX: Always brake for STOPPED cars in your path (prevents collisions with stopped cars)
                        // Increased detection range for stopped cars to 120px (was 80px)
                        let stopped_car_ahead = other_speed < 1.0 && distance < 120.0 && dot > 0.3;
                        
                        // Only consider collision if heading somewhat toward each other (dot > 0.5 means < 60 degrees)
                        if dot > 0.5 || stopped_car_ahead {
                            // Calculate closing velocity (how fast we're approaching)
                            // This is my speed component in the direction of the other car
                            let my_closing_speed = my_speed * dot.max(0.3); // Minimum for stopped cars
                            
                            // For proper relative velocity, we'd need other car's direction too
                            // For now, estimate: if they're also moving fast, they might be approaching
                            // Simplified: use my closing speed as conservative estimate
                            let closing_velocity = my_closing_speed;
                            
                            if closing_velocity > 0.1 {
                                let time_to_collision = distance / closing_velocity;
                                
                                // Priority system: Brake if lower priority OR if stopped car in path
                                // Lower numeric value means HIGHER priority
                                let should_brake = other_priority < self.priority || stopped_car_ahead;
                                
                                if should_brake {
                                    // We should brake for this car
                                    min_time = min_time.min(time_to_collision);
                                    
                                    // Track if this is for a stopped car
                                    if stopped_car_ahead {
                                        self.is_stopped_car_ahead = true;
                                    }
                                    
                                    // Debug: Print TTC calculation for nearby cars
                                    // if distance < 60.0 && time_to_collision < 2.0 {
                                    //     let reason = if stopped_car_ahead { "STOPPED CAR" } else { "priority" };
                                    //     println!("Car {} yields to Car {} ({}) - Distance={:.1}, TTC={:.2}s", 
                                    //         self.id, other_id, reason, distance, time_to_collision);
                                    // }
                                }
                                // If we have higher priority and car is moving, don't brake
                            }
                        }
                    }
                }
            }
        }
        
        min_time
    } 
    
    // Check if emergency braking should be activated
    pub fn check_emergency_braking(&mut self, other_cars: &[(u32, (f32, f32), f32, u32)]) -> bool {
        // Calculate time to collision for all nearby cars
        self.time_to_collision = self.calculate_time_to_collision_with_priority(other_cars);
        
        // Emergency brake activates when TTC is critically low
        if self.time_to_collision < self.emergency_brake_threshold {
            if !self.emergency_brake_active {
                let location = if self.is_in_intersection() { "inside" } else { "approaching" };
                println!("EMERGENCY BRAKE: Car {} ({}) - TTC: {:.2}s", self.id, location, self.time_to_collision);
            }
            self.emergency_brake_active = true;
            true
        } else {
            if self.emergency_brake_active {
                println!("Emergency brake released: Car {} - TTC: {:.2}s", self.id, self.time_to_collision);
            }
            self.emergency_brake_active = false;
            false
        }
    }


    pub fn apply_emergency_brake(&mut self, dt: f32) {
        // CRITICAL FIX: Stop completely if a stopped car is ahead, otherwise slow to 10.0
        if self.is_stopped_car_ahead {
            // Stopped car ahead - MUST stop completely to avoid collision
            self.speed_controller.v_target = 0.0;
            println!("EMERGENCY STOP: Car {} stopping completely for stopped car ahead", self.id);
        } else {
            // Moving car ahead - slow down significantly
            self.speed_controller.v_target = 10.0;
        }
        self.speed_controller.update(dt);
        
        // Move at the emergency brake speed
        if let Some(target) = self.path.get_current_target() {
            let dx = target.x - self.pos.0;
            let dy = target.y - self.pos.1;
            let distance = (dx * dx + dy * dy).sqrt();
            
            if distance > 5.0 {
                let move_distance = self.speed_controller.get_speed() * dt;
                let move_ratio = (move_distance / distance).min(1.0);
                
                self.pos.0 += dx * move_ratio;
                self.pos.1 += dy * move_ratio;
            }
        }
    }

    fn calculate_avoidance_vector_simple(&self, other_pos: (f32, f32), other_speed: f32, _dt: f32) -> (f32, f32) {
        // Calculate vector from this car to other car
        let to_other = (other_pos.0 - self.pos.0, other_pos.1 - self.pos.1);
        let distance = (to_other.0 * to_other.0 + to_other.1 * to_other.1).sqrt();
        
        if distance < 0.1 {
            return (0.0, 0.0); // Avoid division by zero
        }
        
        // Calculate relative velocity
        let relative_velocity = self.speed_controller.get_speed() - other_speed;
        
        // Calculate time to collision
        let time_to_collision = if relative_velocity.abs() > 0.1 {
            distance / relative_velocity.abs()
        } else {
            f32::INFINITY
        };
        
        // Calculate avoidance strength
        let avoidance_strength = if time_to_collision < 1.0 {
            (200.0 / distance).min(100.0) // Very strong avoidance when very close
        } else if time_to_collision < 2.0 {
            (150.0 / distance).min(75.0) // Strong avoidance when close
        } else {
            (80.0 / distance).min(40.0) // Gentle avoidance when far
        };
        
        // Choose perpendicular direction
        let normalized = (to_other.0 / distance, to_other.1 / distance);
        let perpendicular = if self.should_avoid_left_simple(to_other) {
            (-normalized.1, normalized.0)  // Left
        } else {
            (normalized.1, -normalized.0)  // Right
        };
        
        (perpendicular.0 * avoidance_strength, perpendicular.1 * avoidance_strength)
    }
    
    fn should_avoid_left_simple(&self, to_other: (f32, f32)) -> bool {
        // Use car's current direction to determine left/right
        if let Some(target) = self.path.get_current_target() {
            let dx = target.x - self.pos.0;
            let dy = target.y - self.pos.1;
            
            // Cross product to determine if other car is to our right
            let cross_product = dx * to_other.1 - dy * to_other.0;
            cross_product > 0.0 // Positive means other car is to our right, so avoid left
        } else {
            true // Default to avoiding left
        }
    }
    
    // Apply RVO velocity with intersection-based behavior
    pub fn apply_rvo_velocity(&mut self, rvo_velocity: (f32, f32), dt: f32) {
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
                // Check if we're inside the intersection
                if self.is_in_intersection() {
                    // Inside intersection - apply RVO avoidance
                    let rvo_speed = (rvo_velocity.0 * rvo_velocity.0 + rvo_velocity.1 * rvo_velocity.1).sqrt();
                    
                    // Apply RVO speed
                    self.speed_controller.v_target = rvo_speed.max(self.speed_controller.v_min).min(self.speed_controller.v_max);
                    self.speed_controller.update(dt);
                    
                    // Move in the RVO direction if it's significantly different
                    if rvo_speed > 0.1 {
                        let rvo_direction = (rvo_velocity.0 / rvo_speed, rvo_velocity.1 / rvo_speed);
                        let original_direction = (dx / distance, dy / distance);
                        
                        // Calculate angle difference
                        let dot_product = rvo_direction.0 * original_direction.0 + rvo_direction.1 * original_direction.1;
                        let angle_diff = dot_product.acos();
                        
                        // If RVO suggests significantly different direction
                        if angle_diff > 0.35 {
                            // Move in RVO direction
                            let move_distance = self.speed_controller.get_speed() * dt;
                            self.pos.0 += rvo_direction.0 * move_distance;
                            self.pos.1 += rvo_direction.1 * move_distance;
                        } else {
                            // Move in original direction with RVO speed
                            let move_distance = self.speed_controller.get_speed() * dt;
                            let move_ratio = (move_distance / distance).min(1.0);
                            self.pos.0 += dx * move_ratio;
                            self.pos.1 += dy * move_ratio;
                        }
                    } else {
                        // No RVO velocity, use normal path following
                        self.speed_controller.update_with_yield(dt, self.warning_state);
                        let move_distance = self.speed_controller.get_speed() * dt;
                        let move_ratio = (move_distance / distance).min(1.0);
                        self.pos.0 += dx * move_ratio;
                        self.pos.1 += dy * move_ratio;
                    }
                } else {
                    // Outside intersection - drive at normal speed
                    self.speed_controller.v_target = self.speed_controller.v_max;
                    self.speed_controller.update(dt);
                    
                    let move_distance = self.speed_controller.get_speed() * dt;
                    let move_ratio = (move_distance / distance).min(1.0);
                    self.pos.0 += dx * move_ratio;
                    self.pos.1 += dy * move_ratio;
                }
            }
            
            // Time-to-target controller
            let ds = (self.s_target - self.s_now).max(0.001);
            let current_speed = self.speed_controller.get_speed();
            let t_pred = ds / current_speed.max(0.001);
            let e = t_pred - self.t_target;

            let v_adjustment = -self.kp * e;
            let new_v_target = self.speed_controller.v_target + v_adjustment;
            self.speed_controller.v_target = new_v_target.max(self.speed_controller.v_min).min(self.speed_controller.v_max);
            
            if self.s_now >= self.s_target {
                self.s_target += 150.0;
                self.t_target += 150.0 / 150.0;
            }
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

    // ===== SIMPLIFIED DYNAMIC WINDOW APPROACH (DWA) METHODS =====
    
    /// Find the best speed using simplified DWA
    pub fn find_best_speed(&mut self, dt: f32, other_cars: &[(u32, (f32, f32), f32, u32)]) -> Option<SpeedCandidate> {
        let current_speed = self.speed_controller.get_speed();
        
        // Calculate speed window based on current state and acceleration limits
        let (v_min, v_max) = self.dynamic_window.calculate_speed_window(current_speed, dt, &self.speed_controller);
        
        // Sample speeds within the window
        let candidates = self.sample_speeds(v_min, v_max, other_cars);
        
        if candidates.is_empty() {
            return None;
        }
        
        // Find the best candidate
        let best_candidate = candidates.into_iter()
            .max_by(|a, b| a.score.partial_cmp(&b.score).unwrap_or(std::cmp::Ordering::Equal));
        
        self.best_speed_candidate = best_candidate.clone();
        best_candidate
    }
    
    /// Sample different speeds within the dynamic window
    fn sample_speeds(&self, v_min: f32, v_max: f32, other_cars: &[(u32, (f32, f32), f32, u32)]) -> Vec<SpeedCandidate> {
        let mut candidates = Vec::new();
        
        // Sample 5 speeds within the window
        let samples = 5;
        for i in 0..samples {
            let speed = v_min + (v_max - v_min) * (i as f32 / (samples - 1) as f32);
            
            // Skip if speed is too low
            if speed < 10.0 {
                continue;
            }
            
            // Safety clamp: Ensure sampled speed never exceeds v_max
            let clamped_speed = speed.min(self.speed_controller.v_max).max(self.speed_controller.v_min);
            let candidate = self.evaluate_speed(clamped_speed, other_cars);
            candidates.push(candidate);
        }
        
        candidates
    }
    
    /// Evaluate a speed candidate based on multiple criteria
    fn evaluate_speed(&self, speed: f32, other_cars: &[(u32, (f32, f32), f32, u32)]) -> SpeedCandidate {
        let path_score = self.calculate_path_score(speed);
        let obstacle_score = self.calculate_obstacle_score(speed, other_cars);
        let speed_preference = self.calculate_speed_preference(speed);
        
        // Weighted combination of scores
        let total_score = 0.4 * path_score + 0.4 * obstacle_score + 0.2 * speed_preference;
        
        SpeedCandidate {
            speed,
            score: total_score,
            path_score,
            obstacle_score,
            speed_preference,
        }
    }
    
    /// Calculate how well this speed follows the desired path
    fn calculate_path_score(&self, speed: f32) -> f32 {
        if let Some(target) = self.path.get_current_target() {
            let dx = target.x - self.pos.0;
            let dy = target.y - self.pos.1;
            let distance = (dx * dx + dy * dy).sqrt();
            
            if distance < 5.0 {
                return 1.0; // Very close to target
            }
            
            // Higher speed is better for path following
            if speed > 50.0 && speed < 180.0 {
                1.0 // Good speed range
            } else if speed > 20.0 && speed < 200.0 {
                0.7 // Acceptable speed range
            } else {
                0.3 // Too slow or too fast
            }
        } else {
            0.0 // No target available
        }
    }
    
    /// Calculate how safe this speed is from obstacles
    fn calculate_obstacle_score(&self, speed: f32, other_cars: &[(u32, (f32, f32), f32, u32)]) -> f32 {
        let mut min_distance = f32::INFINITY;
        
        for &(other_id, other_pos, _, _) in other_cars {
            if other_id != self.id {
                let distance = self.distance_to_position(other_pos);
                min_distance = min_distance.min(distance);
            }
        }
        
        // Score based on minimum distance to obstacles and speed
        if min_distance > 100.0 {
            // Safe distance - speed doesn't matter much
            if speed > 50.0 { 1.0 } else { 0.8 }
        } else if min_distance > 50.0 {
            // Moderate distance - prefer moderate speed
            if speed > 80.0 && speed < 150.0 { 0.8 } else { 0.5 }
        } else if min_distance > 25.0 {
            // Close distance - prefer slower speed
            if speed < 100.0 { 0.6 } else { 0.2 }
        } else {
            // Very close - prefer very slow speed
            if speed < 60.0 { 0.4 } else { 0.0 }
        }
    }
    
    /// Calculate how close this speed is to the desired speed
    fn calculate_speed_preference(&self, speed: f32) -> f32 {
        let desired_speed = self.speed_controller.v_target;
        let speed_error = (speed - desired_speed).abs();
        let max_error = self.speed_controller.v_max - self.speed_controller.v_min;
        
        // Score is higher for smaller speed error
        1.0 - (speed_error / max_error).min(1.0)
    }
    
    /// Apply the best speed found by DWA
    /// CRITICAL: Inside intersection, this only updates speed - RVO handles movement to avoid double movement
    pub fn apply_dwa_speed(&mut self, candidate: &SpeedCandidate, dt: f32) {
        // Update speed controller with the chosen speed - CLAMP to ensure never exceeds v_max
        self.speed_controller.v_target = candidate.speed
            .max(self.speed_controller.v_min)
            .min(self.speed_controller.v_max);
        self.speed_controller.update(dt);
        
        // CRITICAL FIX: Only move if NOT inside intersection (RVO handles movement inside intersection)
        // This prevents double movement (2x speed bug)
        if !self.is_in_intersection() {
            // Outside intersection - apply movement
            if let Some(target) = self.path.get_current_target() {
                let dx = target.x - self.pos.0;
                let dy = target.y - self.pos.1;
                let distance = (dx * dx + dy * dy).sqrt();
                
                if distance > 5.0 {
                    let move_distance = self.speed_controller.get_speed() * dt;
                    let move_ratio = (move_distance / distance).min(1.0);
                    
                    self.pos.0 += dx * move_ratio;
                    self.pos.1 += dy * move_ratio;
                }
            }
        }
        // Inside intersection: RVO (apply_rvo_velocity) handles movement, DWA only sets speed
    }
}

