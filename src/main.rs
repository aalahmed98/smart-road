extern crate sdl2;

use sdl2::event::Event;
use sdl2::keyboard::Keycode;
use std::time::Duration;
use sdl2::image::LoadTexture;
use sdl2::rect::Rect;
use sdl2::pixels::Color;
use std::collections::HashMap;

// Car dimensions - shared across all cars
const CAR_WIDTH: f32 = 25.0;
const CAR_HEIGHT: f32 = 50.0;
const NEAR_MISS_RADIUS: f32 = 60.0;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
enum Direction {
    North,  // Up arrow - South to North
    South,  // Down arrow - North to South  
    East,   // Right arrow - West to East
    West,   // Left arrow - East to West
}

#[derive(Debug, Clone)]
struct Waypoint {
    x: f32,
    y: f32,
}

#[derive(Debug, Clone)]
struct Path {
    waypoints: Vec<Waypoint>,
    current_waypoint: usize,
    is_loop: bool,
}

impl Path {
    fn new(waypoints: Vec<Waypoint>, is_loop: bool) -> Self {
        Self {
            waypoints,
            current_waypoint: 0,
            is_loop,
        }
    }
    
    fn get_current_target(&self) -> Option<&Waypoint> {
        self.waypoints.get(self.current_waypoint)
    }
    
    fn advance_to_next(&mut self) -> bool {
        if self.current_waypoint + 1 < self.waypoints.len() {
            self.current_waypoint += 1;
            true
        } else if self.is_loop {
            self.current_waypoint = 0;
            true
        } else {
            false // Path completed
        }
    }
    
    fn is_complete(&self) -> bool {
        !self.is_loop && self.current_waypoint >= self.waypoints.len()
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
enum SpeedState {
    Stop,
    Slow,
    Cruise,
    Fast,
}

#[derive(Debug, Clone, Copy, PartialEq)]
enum WarningState {
    None,
    Green,  // 200px away
    Red,    // 100px away
}

impl SpeedState {
    fn target_speed(&self) -> f32 {
        match self {
            SpeedState::Stop => 0.0,
            SpeedState::Slow => 80.0,
            SpeedState::Cruise => 150.0,
            SpeedState::Fast => 200.0,
        }
    }
}

#[derive(Debug, Clone)]
struct SpeedController {
    v_min: f32,
    v_max: f32,
    a_accel: f32,
    a_brake: f32,
    v_target: f32,
    current_speed: f32,
}

impl SpeedController {
    fn new(initial_speed: f32) -> Self {
        Self {
            v_min: 60.0,
            v_max: 220.0,
            a_accel: 500.0,
            a_brake: -800.0,
            v_target: initial_speed,
            current_speed: initial_speed,
        }
    }
    
    fn update(&mut self, dt: f32) {
        // Calculate desired speed change
        let dv = self.v_target - self.current_speed;

        // Apply acceleration limits
        let dv_limited = if dv > 0.0 {
            dv.min(self.a_accel * dt)
        } else if dv < 0.0 {
            dv.max(self.a_brake * dt)
        } else {
            dv
        };

        // Update speed and clamp to limits
        self.current_speed = (self.current_speed + dv_limited)
            .max(self.v_min)
            .min(self.v_max);
    }
    
    fn get_speed(&self) -> f32 {
        self.current_speed
    }

    fn update_with_yield(&mut self, dt: f32, warning_state: WarningState) {
        match warning_state {
            WarningState::Red => {
                // Red warning: slowest speed or stop
                self.v_target = self.v_min; // Use minimum speed (60.0)
            }
            WarningState::Green => {
                // Green warning: slow speed
                self.v_target = 80.0; // Slow speed
            }
            WarningState::None => {
                // No warning: use normal speed (will be set by time-to-target controller)
            }
        }
        self.update(dt);
    }
}

#[derive(Debug)]
struct Car {
    id: u32,              
    pos: (f32, f32),      
    path: Path,
    speed_controller: SpeedController, 
    active: bool,
    s_now: f32,
    s_target: f32,    // path distance
    t_target: f32,    // absolute time you want to be at s_target 
    Kp: f32,          // to control speed increase/decrease (for smooth changes in speed)
    near_miss_count: u32,
    collision_count: u32,
    is_colliding: bool,
    is_near_miss: bool,
    is_yielding: bool,
    conflict_distance: f32, // Distance to conflict zone
    base_speed: f32, //speed before yielding
    intersection_entry_time: f32, // When car entered intersection
    warning_state: WarningState, // Current warning state based on distance
}

#[derive(Debug, Clone, Copy, PartialEq)]
enum CollisionStatus {
    None,
    NearMiss,
    Collision,
}

impl Car {
    fn new(id: u32, start_pos: (f32, f32), path: Path, initial_speed: f32) -> Self {
        Self {
            id,
            pos: start_pos,
            path,
            speed_controller: SpeedController::new(initial_speed),
            active: true,
            s_now: 0.0, 
            s_target: 150.0,
            t_target: 5.0,    
            Kp: 0.8,          // Tune this between 0.5-1.2
            near_miss_count: 0,
            collision_count: 0,
            is_colliding: false,
            is_near_miss: false,
            is_yielding: false,
            conflict_distance: f32::INFINITY, // or some large value
            base_speed: initial_speed,
            intersection_entry_time: 0.0,
            warning_state: WarningState::None,
        }
    }
    
    fn update(&mut self, dt: f32) {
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
                
                let distance_moved  = move_ratio * distance;
                self.s_now += distance_moved;

                self.pos.0 += dx * move_ratio;
                self.pos.1 += dy * move_ratio;
            }
            
            // Time-to-target controller
            let ds = (self.s_target - self.s_now).max(0.001); // Remaining distance
            let current_speed = self.speed_controller.get_speed();
            let t_pred = ds / current_speed.max(0.001); // Predicted arrival time
            let e = t_pred - self.t_target; // Timing error (positive = late, negative = early)

            let v_adjustment = -self.Kp * e;
            let new_v_target = self.speed_controller.v_target + v_adjustment;
            self.speed_controller.v_target = new_v_target.max(self.speed_controller.v_min).min(self.speed_controller.v_max);
            
            // Roll target forward when reached
            if self.s_now >= self.s_target {
                self.s_target += 150.0; // Move target 150 pixels ahead
                self.t_target += 150.0 / 150.0; // Adjust time based on nominal speed
            }
        }
    }
    
    fn check_collision(car1: &Car, car2: &Car) -> CollisionStatus {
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

struct CarManager<'a> {
    cars: Vec<Car>,
    car_texture: &'a sdl2::render::Texture<'a>,
    lanes: HashMap<Direction, Vec<Path>>,
    next_car_id: u32,
    max_cars: usize,
    total_collisions: u32,
    total_near_misses: u32,
    collision_pairs: Vec<(u32, u32)>,  // Track which car IDs collided
    radar_system: RadarSystem,
    conflict_detector: ConflictDetector,
    show_hitboxes: bool,  // Toggle for hitbox visualization
}

impl<'a> CarManager<'a> {
    fn new(car_texture: &'a sdl2::render::Texture<'a>) -> Self {
        Self {
            cars: Vec::new(),
            car_texture,
            lanes: create_directional_lanes(),
            next_car_id: 0,
            max_cars: 50, // Increased limit for more cars
            total_collisions: 0,
            total_near_misses: 0,
            collision_pairs: Vec::new(),
            radar_system: RadarSystem::new(),
            conflict_detector: ConflictDetector { prediction_time: 1.0 },
            show_hitboxes: false,
        }
    }
    
    fn add_car(&mut self, car: Car) {
        if self.cars.len() < self.max_cars {
            self.cars.push(car);
        }
    }
    
    fn spawn_car_in_direction(&mut self, direction: Direction) {
        if self.cars.len() >= self.max_cars {
            return;
        }
        
        if let Some(lanes) = self.lanes.get(&direction) {
            let lane_index = (self.next_car_id as usize) % 3;
            let path = lanes[lane_index].clone();
            let start_pos = (path.waypoints[0].x, path.waypoints[0].y);
            let car = Car::new(self.next_car_id, start_pos, path, 150.0); //150.0 is initial speed. it can be changed to make cars spawn with a faster initial speed
            self.add_car(car);
            self.next_car_id += 1;
        }
    }
    
    fn spawn_car_random(&mut self) {
        let directions = [Direction::North, Direction::South, Direction::East, Direction::West];
        let direction = directions[self.next_car_id as usize % 4];
        self.spawn_car_in_direction(direction);
    }
    
    fn update_all(&mut self, dt: f32) {
        // Remove inactive cars first
        self.cars.retain(|car| car.active);
        
        // Track intersection entry times
        for car in &mut self.cars {
            if car.active && self.radar_system.is_in_intersection(car.pos) && car.intersection_entry_time == 0.0 {
                car.intersection_entry_time = std::time::SystemTime::now()
                    .duration_since(std::time::UNIX_EPOCH)
                    .unwrap_or_default()
                    .as_secs_f32();
            }
        }
        
        // Detect cars in intersection
        self.radar_system.detect_cars(&self.cars);
        
        // Detect conflicts and set yielding status
        let conflicts = self.radar_system.detect_conflicts(self.conflict_detector.prediction_time);
        if !conflicts.is_empty() {
            println!("Detected {} conflicts", conflicts.len());
        }
        self.resolve_conflicts(conflicts);
        
        for car in &mut self.cars {
            car.update(dt);
        }
        // Check for collisions after all cars have moved
        self.check_all_collisions();
    }
    fn render_all(&self, canvas: &mut sdl2::render::Canvas<sdl2::video::Window>) -> Result<(), String> {
        for car in &self.cars {
            if car.active {
                let mut angle = 0.0; // Default angle (no rotation)
                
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
                
                // Calculate angle in degrees
                angle = direction.1.atan2(direction.0) * 180.0 / std::f32::consts::PI;
                
                // Adjust angle based on direction to make car face forward
                // Since car texture has front at top, we need to adjust for each direction
                if direction.0 > 0.0 && direction.1.abs() < 0.5 {
                    // Moving right (East) - car should face right
                    angle = 90.0;
                } else if direction.0 < 0.0 && direction.1.abs() < 0.5 {
                    // Moving left (West) - car should face left  
                    angle = 270.0;
                } else if direction.1 > 0.0 && direction.0.abs() < 0.5 {
                    // Moving down (South) - car should face down
                    angle = 0.0;
                } else if direction.1 < 0.0 && direction.0.abs() < 0.5 {
                    // Moving up (North) - car should face up
                    angle = 180.0;
                } else {
                    // Diagonal movement - use calculated angle with offset
                    angle += 0.0; // No offset needed for diagonal
                }
                
                // Flip y-axis for rendering
                let flipped_y = 1000.0 - car.pos.1;
                
                // Create destination rectangle
                let dest_rect = Rect::new(
                    (car.pos.0 - CAR_WIDTH / 2.0) as i32,
                    (flipped_y - CAR_HEIGHT / 2.0) as i32,
                    CAR_WIDTH as u32,
                    CAR_HEIGHT as u32
                );
                
                // Copy with rotation (or without if angle is 0)
                canvas.copy_ex(
                    &self.car_texture,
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

    fn check_all_collisions(&mut self) {
        // Reset visual states first
        for car in &mut self.cars {
            car.is_colliding = false;
            car.is_near_miss = false;
        }
        
        // Clear previous collision pairs
        self.collision_pairs.clear();
        
        for i in 0..self.cars.len() {
            for j in (i + 1)..self.cars.len() {
                let collision_status = Car::check_collision(&self.cars[i], &self.cars[j]);
                
                match collision_status {
                    CollisionStatus::Collision => {
                        self.cars[i].collision_count += 1;
                        self.cars[j].collision_count += 1;
                        
                        // Set visual states
                        self.cars[i].is_colliding = true;
                        self.cars[j].is_colliding = true;
                        
                        // Update global statistics
                        self.total_collisions += 1;
                        self.collision_pairs.push((self.cars[i].id, self.cars[j].id));
                    }
                    CollisionStatus::NearMiss => {
                        self.cars[i].near_miss_count += 1;
                        self.cars[j].near_miss_count += 1;
                        
                        // Set visual states (but don't draw circles)
                        self.cars[i].is_near_miss = true;
                        self.cars[j].is_near_miss = true;
                        
                        // Update global statistics
                        self.total_near_misses += 1;
                    }
                    CollisionStatus::None => {

                    }
                }
            }
        }
    }
    
    fn get_stats(&self) -> (u32, u32, usize, u32) {
        let active_cars = self.cars.len();
        let total_cars_spawned = self.next_car_id;
        (self.total_collisions, self.total_near_misses, active_cars, total_cars_spawned)
    }
    
    fn resolve_conflicts(&mut self, conflicts: Vec<(u32, u32)>) {
        // Reset all yielding status and warning states
        for car in &mut self.cars {
            car.is_yielding = false;
            car.conflict_distance = f32::INFINITY;
            car.warning_state = WarningState::None;
        }
        
        // Process each conflict
        for (car1_id, car2_id) in conflicts {
            if let (Some(car1), Some(car2)) = (
                self.cars.iter().find(|c| c.id == car1_id),
                self.cars.iter().find(|c| c.id == car2_id)
            ) {
                // Create detected cars for priority calculation
                let detected_car1 = DetectedCar {
                    car_id: car1.id,
                    position: car1.pos,
                    velocity: self.radar_system.calculate_velocity(car1),
                    direction: self.radar_system.get_car_direction(car1),
                    entry_time: car1.intersection_entry_time,
                    path_type: self.radar_system.determine_path_type(car1),
                };
                
                let detected_car2 = DetectedCar {
                    car_id: car2.id,
                    position: car2.pos,
                    velocity: self.radar_system.calculate_velocity(car2),
                    direction: self.radar_system.get_car_direction(car2),
                    entry_time: car2.intersection_entry_time,
                    path_type: self.radar_system.determine_path_type(car2),
                };
                
                let (priority1, priority2) = self.radar_system.calculate_priority(&detected_car1, &detected_car2);
                
                // Set yielding status and warning states based on priority and distance
                if let Some(car1) = self.cars.iter_mut().find(|c| c.id == car1_id) {
                    if priority1 == Priority::Low {
                        car1.is_yielding = true;
                        let distance = self.radar_system.calculate_distance_to_conflict(car1.pos);
                        car1.conflict_distance = distance;
                        
                        // Set warning state based on distance
                        if distance <= 100.0 {
                            car1.warning_state = WarningState::Red;
                        } else if distance <= 200.0 {
                            car1.warning_state = WarningState::Green;
                        }
                        
                        println!("Car {} is yielding, distance: {:.1}px, warning: {:?}", car1.id, distance, car1.warning_state);
                    }
                }
                
                if let Some(car2) = self.cars.iter_mut().find(|c| c.id == car2_id) {
                    if priority2 == Priority::Low {
                        car2.is_yielding = true;
                        let distance = self.radar_system.calculate_distance_to_conflict(car2.pos);
                        car2.conflict_distance = distance;
                        
                        // Set warning state based on distance
                        if distance <= 100.0 {
                            car2.warning_state = WarningState::Red;
                        } else if distance <= 200.0 {
                            car2.warning_state = WarningState::Green;
                        }
                        
                        println!("Car {} is yielding, distance: {:.1}px, warning: {:?}", car2.id, distance, car2.warning_state);
                    }
                }
            }
        }
    }
    
    fn toggle_hitboxes(&mut self) {
        self.show_hitboxes = !self.show_hitboxes;
    }
    
    fn draw_collision_indicators(&self, canvas: &mut sdl2::render::Canvas<sdl2::video::Window>) -> Result<(), String> {
        if self.show_hitboxes {
            self.draw_hitboxes(canvas)?;
        }
        // No circle indicators - only hitbox visualization
        Ok(())
    }
    
    fn draw_hitboxes(&self, canvas: &mut sdl2::render::Canvas<sdl2::video::Window>) -> Result<(), String> {
        for car in &self.cars {
            if car.active {
                // Calculate car's rotation angle (match car rendering logic exactly)
                let rotation = if let Some(target) = car.path.get_current_target() {
                    let dx = target.x - car.pos.0;
                    let dy = target.y - car.pos.1;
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
                };
                
                // Create hitbox (50% bigger than car)
                let hitbox = Hitbox {
                    center: car.pos,
                    width: CAR_WIDTH * 1.5,  // 50% bigger
                    height: CAR_HEIGHT * 1.5,  // 50% bigger
                    rotation,
                };
                
                // Determine hitbox color based on car status and warning state
                let color = if car.is_colliding {
                    Color::RGBA(255, 0, 0, 200)  // Red for collision
                } else if car.is_near_miss {
                    Color::RGBA(255, 255, 0, 200)  // Yellow for near-miss
                } else if car.warning_state == WarningState::Red {
                    Color::RGBA(255, 0, 0, 200)  // Red for red warning (100px)
                } else if car.warning_state == WarningState::Green {
                    Color::RGBA(0, 255, 0, 200)  // Green for green warning (200px)
                } else if car.is_yielding {
                    Color::RGBA(255, 165, 0, 200)  // Orange for yielding (fallback)
                } else {
                    Color::RGBA(255, 255, 255, 200)  // White for normal
                };
                
                self.draw_rotated_rectangle(canvas, &hitbox, color)?;
            }
        }
        Ok(())
    }
    
    fn draw_rotated_rectangle(&self, canvas: &mut sdl2::render::Canvas<sdl2::video::Window>, hitbox: &Hitbox, color: Color) -> Result<(), String> {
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
    
    
    fn draw_intersection_markers(&self, canvas: &mut sdl2::render::Canvas<sdl2::video::Window>) -> Result<(), String> {
        // Draw red dots to mark intersection area corners
        canvas.set_draw_color(Color::RGBA(255, 0, 0, 255));
        

        self.draw_red_dot(canvas, 675.0, 700.0)?;
        self.draw_red_dot(canvas, 325.0, 700.0)?;
        self.draw_red_dot(canvas, 675.0, 360.0)?;
        self.draw_red_dot(canvas, 325.0, 360.0)?;
        
        
        Ok(())
    }
    
    fn draw_red_dot(&self, canvas: &mut sdl2::render::Canvas<sdl2::video::Window>, x: f32, y: f32) -> Result<(), String> {
        // Flip y-coordinate for rendering (assuming your coordinates are from bottom-left origin)
        let flipped_y = 1000.0 - y;
        
        // Draw a bigger circle around the point to make it more visible (3x bigger)
        for i in -10..=10 {
            for j in -10..=10 {
                if i*i + j*j <= 100 { // Bigger circle (radius 10 instead of 3)
                    canvas.draw_point(sdl2::rect::Point::new((x as i32) + i, (flipped_y as i32) + j))?;
                }
            }
        }
        
        Ok(())
    }
}

struct RadarSystem {
    intersection_bounds: (f32, f32, f32, f32), // x_min, y_min, x_max, y_max
    detected_cars: Vec<DetectedCar>,
}

struct DetectedCar {
    car_id: u32,
    position: (f32, f32),
    velocity: (f32, f32),
    direction: Direction,
    entry_time: f32, // When they entered intersection
    path_type: PathType, // straight, left_turn, right_turn
}

//we are putting this because diffrent dirctions will have diffrent priorities
#[derive(PartialEq)]
enum PathType {
    Straight,
    LeftTurn,
    RightTurn,
}

struct Hitbox {
    center: (f32, f32),
    width: f32,
    height: f32,
    rotation: f32, // in radians
}

struct ConflictDetector {
    prediction_time: f32, // Configurable (start with 1.0)
}

impl Hitbox {
    fn predict_position(&self, velocity: (f32, f32), time_ahead: f32) -> Hitbox {
        Hitbox {
            center: (
                self.center.0 + velocity.0 * time_ahead,
                self.center.1 + velocity.1 * time_ahead
            ),
            width: self.width,
            height: self.height,
            rotation: self.rotation,
        }
    }
    
    fn sat_intersect(&self, other: &Hitbox) -> bool {
        // Get the 4 axes to test (2 from each rectangle)
        let axes = self.get_axes();
        let other_axes = other.get_axes();
        
        // Test all axes
        for axis in axes.iter().chain(other_axes.iter()) {
            if !self.overlaps_on_axis(other, *axis) {
                return false; // Separating axis found
            }
        }
        
        true // All axes overlap, rectangles intersect
    }
    
    fn get_axes(&self) -> Vec<(f32, f32)> {
        let cos = self.rotation.cos();
        let sin = self.rotation.sin();
        
        vec![
            (cos, sin),           // First axis
            (-sin, cos),          // Second axis (perpendicular)
        ]
    }
    
    fn overlaps_on_axis(&self, other: &Hitbox, axis: (f32, f32)) -> bool {
        let self_proj = self.project_onto_axis(axis);
        let other_proj = other.project_onto_axis(axis);
        
        // Check if projections overlap
        self_proj.0 <= other_proj.1 && other_proj.0 <= self_proj.1
    }
    
    fn project_onto_axis(&self, axis: (f32, f32)) -> (f32, f32) {
        // Project rectangle corners onto axis
        let corners = self.get_corners();
        let mut min = f32::INFINITY;
        let mut max = f32::NEG_INFINITY;
        
        for corner in corners {
            let dot = corner.0 * axis.0 + corner.1 * axis.1;
            min = min.min(dot);
            max = max.max(dot);
        }
        
        (min, max)
    }
    
    fn get_corners(&self) -> Vec<(f32, f32)> {
        let cos = self.rotation.cos();
        let sin = self.rotation.sin();
        let half_width = self.width / 2.0;
        let half_height = self.height / 2.0;
        
        vec![
            // Top-left
            (self.center.0 + (-half_width * cos - half_height * sin),
             self.center.1 + (-half_width * sin + half_height * cos)),
            // Top-right
            (self.center.0 + (half_width * cos - half_height * sin),
             self.center.1 + (half_width * sin + half_height * cos)),
            // Bottom-right
            (self.center.0 + (half_width * cos + half_height * sin),
             self.center.1 + (half_width * sin - half_height * cos)),
            // Bottom-left
            (self.center.0 + (-half_width * cos + half_height * sin),
             self.center.1 + (-half_width * sin - half_height * cos)),
        ]
    }
}

#[derive(PartialEq)]
enum Priority {
    High,    // Right turn or first to arrive
    Medium,  // Straight through
    Low,     // Left turn or later arrival
}

impl RadarSystem {

    fn new() -> Self {
        Self {
            intersection_bounds: (325.0, 360.0, 675.0, 700.0), // Your intersection coordinates
            detected_cars: Vec::new(),
        }
    }

    fn detect_cars(&mut self, cars: &[Car]) {
        self.detected_cars.clear();
        
        for car in cars {
            if car.active && self.is_in_intersection(car.pos) {
                let detected_car = DetectedCar {
                    car_id: car.id,
                    position: car.pos,
                    velocity: self.calculate_velocity(car),
                    direction: self.get_car_direction(car),
                    entry_time: 0.0, // You'll need to track this
                    path_type: self.determine_path_type(car),
                };
                self.detected_cars.push(detected_car);
            }
        }
    }

    fn calculate_priority(&self, car1: &DetectedCar, car2: &DetectedCar) -> (Priority, Priority) {
        
        // Right turns always win
        if car1.path_type == PathType::RightTurn && car2.path_type != PathType::RightTurn {
            return (Priority::High, Priority::Low);
        }
        if car2.path_type == PathType::RightTurn && car1.path_type != PathType::RightTurn {
            return (Priority::Low, Priority::High);
        }
        
        // Otherwise, first to arrive gets priority
        if car1.entry_time < car2.entry_time {
            (Priority::High, Priority::Low)
        } else {
            (Priority::Low, Priority::High)
        }
    }

    fn is_in_intersection(&self, pos: (f32, f32)) -> bool {
        pos.0 >= self.intersection_bounds.0 && pos.0 <= self.intersection_bounds.2 &&
        pos.1 >= self.intersection_bounds.1 && pos.1 <= self.intersection_bounds.3
    }
    
    fn calculate_velocity(&self, car: &Car) -> (f32, f32) {
        // Calculate velocity based on car's current movement
        if let Some(target) = car.path.get_current_target() {
            let dx = target.x - car.pos.0;
            let dy = target.y - car.pos.1;
            let distance = (dx * dx + dy * dy).sqrt();
            
            if distance > 0.0 {
                let speed = car.speed_controller.get_speed();
                (dx / distance * speed, dy / distance * speed)
            } else {
                (0.0, 0.0)
            }
        } else {
            (0.0, 0.0)
        }
    }
    
    fn get_car_direction(&self, car: &Car) -> Direction {
        if let Some(target) = car.path.get_current_target() {
            let dx = target.x - car.pos.0;
            let dy = target.y - car.pos.1;
            
            // Determine primary direction based on movement vector
            if dx.abs() > dy.abs() {
                // Horizontal movement
                if dx > 0.0 {
                    Direction::East  // Moving right
                } else {
                    Direction::West  // Moving left
                }
            } else {
                // Vertical movement
                if dy > 0.0 {
                    Direction::South // Moving down
                } else {
                    Direction::North // Moving up
                }
            }
        } else {
            Direction::North // Default fallback
        }
    }
    
    fn determine_path_type(&self, car: &Car) -> PathType {
        if car.path.waypoints.len() < 2 {
            return PathType::Straight;
        }
        
        // Get the first two waypoints to determine initial direction
        let start = &car.path.waypoints[0];
        let second = &car.path.waypoints[1];
        
        // Get the last two waypoints to determine final direction
        let last = &car.path.waypoints[car.path.waypoints.len() - 1];
        let second_last = &car.path.waypoints[car.path.waypoints.len() - 2];
        
        let initial_direction = self.get_direction_vector(start, second);
        let final_direction = self.get_direction_vector(second_last, last);
        
        // Calculate the turn angle
        let turn_angle = self.calculate_turn_angle(initial_direction, final_direction);
        
        // Classify based on turn angle
        if turn_angle > 45.0 {
            PathType::RightTurn
        } else if turn_angle < -45.0 {
            PathType::LeftTurn
        } else {
            PathType::Straight
        }
    }
    
    fn get_direction_vector(&self, from: &Waypoint, to: &Waypoint) -> (f32, f32) {
        let dx = to.x - from.x;
        let dy = to.y - from.y;
        let length = (dx * dx + dy * dy).sqrt();
        
        if length > 0.0 {
            (dx / length, dy / length)
        } else {
            (0.0, 0.0)
        }
    }
    
    fn calculate_turn_angle(&self, initial: (f32, f32), final_direction: (f32, f32)) -> f32 {
        // Calculate the angle between two direction vectors
        let dot = initial.0 * final_direction.0 + initial.1 * final_direction.1;
        let cross = initial.0 * final_direction.1 - initial.1 * final_direction.0;
        
        // Convert to degrees
        let angle_rad = cross.atan2(dot);
        angle_rad * 180.0 / std::f32::consts::PI
    }

    fn detect_conflicts(&self, prediction_time: f32) -> Vec<(u32, u32)> {
        let mut conflicts = Vec::new();
        
        for i in 0..self.detected_cars.len() {
            for j in (i + 1)..self.detected_cars.len() {
                let car1 = &self.detected_cars[i];
                let car2 = &self.detected_cars[j];
                
                if self.will_collide(car1, car2, prediction_time) {
                    conflicts.push((car1.car_id, car2.car_id));
                }
            }
        }
        
        conflicts
    }
    
    fn will_collide(&self, car1: &DetectedCar, car2: &DetectedCar, time_ahead: f32) -> bool {
        // Calculate rotation angles for both cars
        let rotation1 = self.calculate_rotation(car1.velocity);
        let rotation2 = self.calculate_rotation(car2.velocity);
        
        // Create hitboxes for both cars (50% bigger than car)
        let hitbox1 = Hitbox {
            center: car1.position,
            width: CAR_WIDTH * 1.5,  // 50% bigger
            height: CAR_HEIGHT * 1.5,  // 50% bigger
            rotation: rotation1,
        };
        
        let hitbox2 = Hitbox {
            center: car2.position,
            width: CAR_WIDTH * 1.5,  // 50% bigger
            height: CAR_HEIGHT * 1.5,  // 50% bigger
            rotation: rotation2,
        };
        
        // Predict future positions
        let future_hitbox1 = hitbox1.predict_position(car1.velocity, time_ahead);
        let future_hitbox2 = hitbox2.predict_position(car2.velocity, time_ahead);
        
        // Check for intersection
        future_hitbox1.sat_intersect(&future_hitbox2)
    }
    
    fn calculate_rotation(&self, velocity: (f32, f32)) -> f32 {
        // Calculate rotation angle from velocity vector (match car rendering logic exactly)
        let distance = (velocity.0 * velocity.0 + velocity.1 * velocity.1).sqrt();
        
        if distance > 0.0 {
            let direction = (velocity.0 / distance, velocity.1 / distance);
            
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
                velocity.1.atan2(velocity.0)
            }
        } else {
            0.0
        }
    }
    
    fn calculate_distance_to_conflict(&self, car_pos: (f32, f32)) -> f32 {
        // Calculate distance from car to the nearest edge of the intersection
        let (x_min, y_min, x_max, y_max) = self.intersection_bounds;
        
        // Calculate distance to each edge of the intersection
        let dist_to_left = (car_pos.0 - x_min).abs();
        let dist_to_right = (car_pos.0 - x_max).abs();
        let dist_to_top = (car_pos.1 - y_min).abs();
        let dist_to_bottom = (car_pos.1 - y_max).abs();
        
        // If car is inside intersection, distance is 0
        if car_pos.0 >= x_min && car_pos.0 <= x_max && car_pos.1 >= y_min && car_pos.1 <= y_max {
            return 0.0;
        }
        
        // If car is outside, calculate minimum distance to intersection boundary
        let min_horizontal = dist_to_left.min(dist_to_right);
        let min_vertical = dist_to_top.min(dist_to_bottom);
        
        // For cars outside the intersection, use the minimum distance to any edge
        if car_pos.0 < x_min || car_pos.0 > x_max {
            if car_pos.1 < y_min || car_pos.1 > y_max {
                // Car is in a corner - use diagonal distance
                min_horizontal.min(min_vertical)
            } else {
                // Car is to the side - use horizontal distance
                min_horizontal
            }
        } else {
            // Car is above or below - use vertical distance
            min_vertical
        }
    }
}

// Directional lane system - 4 directions, 3 lanes each = 12 total lanes
fn create_directional_lanes() -> HashMap<Direction, Vec<Path>> {
    let mut lanes = HashMap::new();
    
    // North direction (South to North) - Up arrow
    let north_lanes = vec![
        // left turn 
        Path::new(vec![
            Waypoint { x: 525.0, y: -100.0 },
            Waypoint { x: 525.0, y: 550.0 },  
            Waypoint { x: -100.0, y: 550.0 }, 
        ], false),
        
        // stright path
        Path::new(vec![
            Waypoint { x: 575.0, y: -100.0 },
            Waypoint { x: 575.0, y: 100.0 }, 
            Waypoint { x: 575.0, y: 1100.0 }, 
        ], false),
        
        // right turn
        Path::new(vec![
            Waypoint { x: 625.0, y: -100.0 }, 
            Waypoint { x: 625.0, y: 400.0 }, 
            Waypoint { x: 1200.0, y: 400.0 },

        ], false),
    ];
    lanes.insert(Direction::North, north_lanes);
    
    // South direction (North to South) - Down arrow
    let south_lanes = vec![
        // right turn
        Path::new(vec![
            Waypoint { x: 375.0, y: 1100.0 }, 
            Waypoint { x: 375.0, y: 650.0 },  
            Waypoint { x: -100.0, y: 650.0 }, 
        ], false),
        
        // stright
        Path::new(vec![
            Waypoint { x: 425.0, y: 1100.0 }, 
            Waypoint { x: 425.0, y: 500.0 },  
            Waypoint { x: 425.0, y: -100.0 }, 
        ], false),
        
        // left turn
        Path::new(vec![
            Waypoint { x: 475.0, y: 1100.0 }, 
            Waypoint { x: 475.0, y: 500.0 },  
            Waypoint { x: 1100.0, y: 500.0 }, 
        ], false),
    ];
    lanes.insert(Direction::South, south_lanes);
    
    // East direction (West to East) - Right arrow
    let east_lanes = vec![
        // left
        Path::new(vec![
            Waypoint { x: -100.0, y: 500.0 }, // Start off-screen left
            Waypoint { x: 525.0, y: 500.0 },  // Enter screen
            Waypoint { x: 525.0, y: 1100.0 }, // Exit off-screen right
        ], false),
        
        // stright
        Path::new(vec![
            Waypoint { x: -100.0, y: 450.0 }, // Start off-screen left
            Waypoint { x: 900.0, y: 450.0 },  // Enter screen, curve up
            Waypoint { x: 1200.0, y: 450.0 }, // Exit off-screen right
        ], false),
        
        // right
        Path::new(vec![
            Waypoint { x: -100.0, y: 400.0 }, // Start off-screen left
            Waypoint { x: 375.0, y: 400.0 },  // Enter screen, curve down
            Waypoint { x: 375.0, y: -100.0 }, // Exit off-screen right
        ], false),
    ];
    lanes.insert(Direction::East, east_lanes);
    
    // West direction (East to West) - Left arrow
    let west_lanes = vec![
        // left
        Path::new(vec![
            Waypoint { x: 1100.0, y: 550.0 }, // Start off-screen right
            Waypoint { x: 475.0, y: 550.0 },  // Enter screen
            Waypoint { x: 475.0, y: -100.0 }, // Exit off-screen left
        ], false),
        
        // stright
        Path::new(vec![
            Waypoint { x: 1100.0, y: 600.0 }, // Start off-screen right
            Waypoint { x: 100.0, y: 600.0 },  // Enter screen, curve up
            Waypoint { x: -200.0, y: 600.0 }, // Exit off-screen left
        ], false),
        
        // right
        Path::new(vec![
            Waypoint { x: 1100.0, y: 650.0 }, // Start off-screen right
            Waypoint { x: 625.0, y: 650.0 },  // Enter screen, curve down
            Waypoint { x: 625.0, y: 1100.0 }, // Exit off-screen left
        ], false),
    ];
    lanes.insert(Direction::West, west_lanes);
    
    lanes
}

// Simple grid overlay function
fn draw_grid(canvas: &mut sdl2::render::Canvas<sdl2::video::Window>) -> Result<(), String> {
    canvas.set_draw_color(Color::RGBA(255, 255, 255, 100));
    
    // Draw 10x10 grid
    for i in 0..=10 {
        let pos = (i * 100) as i32;
        canvas.draw_line(sdl2::rect::Point::new(pos, 0), sdl2::rect::Point::new(pos, 1000))?;
        canvas.draw_line(sdl2::rect::Point::new(0, pos), sdl2::rect::Point::new(1000, pos))?;
    }
    
    Ok(())
}

pub fn main() -> Result<(), String> {
    let sdl_context = sdl2::init()?;
    let video_subsystem = sdl_context.video()?;

    let window = video_subsystem
        .window("rust-sdl2 demo: Video", 1000, 1000)
        .position_centered()
        .opengl()
        .build()
        .map_err(|e| e.to_string())?;

    let mut canvas = window.into_canvas().build().map_err(|e| e.to_string())?;

    //add background here

    let texture_creator = canvas.texture_creator();
    let bg_texture = texture_creator.load_texture("assets/road-layout.png")?;
    let car_texture = texture_creator.load_texture("assets/car.jpg")?;
    
    // Create car manager - starts with no cars
    let mut car_manager = CarManager::new(&car_texture);

    // Grid toggle - press 'G' to show/hide grid
    let mut show_grid = false;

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
                Event::KeyDown { keycode: Some(key), .. } => {
                    match key {
                        Keycode::Up => {
                            car_manager.spawn_car_in_direction(Direction::North);
                        }
                        Keycode::Down => {
                            car_manager.spawn_car_in_direction(Direction::South);
                        }
                        Keycode::Left => {
                            car_manager.spawn_car_in_direction(Direction::West);
                        }
                        Keycode::Right => {
                            car_manager.spawn_car_in_direction(Direction::East);
                        }
                        Keycode::R => {
                            car_manager.spawn_car_random();
                        }
                        Keycode::G => {
                            show_grid = !show_grid;
                        }
                        Keycode::H => {
                            car_manager.toggle_hitboxes();
                        }
                        _ => {}
                    }
                }
                _ => {}
            }
        }

        // --- Timing ---
        let dt = last_frame.elapsed().as_secs_f32();
        last_frame = std::time::Instant::now();

        // --- Update all cars ---
        car_manager.update_all(dt);

        // --- Render ---
        canvas.clear();
        canvas.copy(&bg_texture, None, None)?;
        car_manager.render_all(&mut canvas)?;
        car_manager.draw_collision_indicators(&mut canvas)?; 
        car_manager.draw_intersection_markers(&mut canvas)?; // Draw red dots for intersection mapping

        
        
        // Draw grid overlay if enabled
        if show_grid {
            draw_grid(&mut canvas)?;
        }
        
        canvas.present();
        ::std::thread::sleep(Duration::from_millis(16));

    }

    Ok(())
}