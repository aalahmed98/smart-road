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
const COLLISION_RADIUS: f32 = 30.0;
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


impl SpeedState {
    fn target_speed(&self) -> f32 {
        match self {
            SpeedState::Stop => 0.0,
            SpeedState::Slow => 80.0,
            SpeedState::Cruise => 150.0,
            SpeedState::Fast => 420.0,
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
    collision_radius: f32,
    near_miss_count: u32,
    collision_count: u32,
    is_colliding: bool,
    is_near_miss: bool,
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
            collision_radius: COLLISION_RADIUS,
            near_miss_count: 0,
            collision_count: 0,
            is_colliding: false,
            is_near_miss: false,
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
                // Update speed controller to change speed
                self.speed_controller.update(dt);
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
        if distance < COLLISION_RADIUS {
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
                        
                        // Set visual states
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
    
    fn draw_collision_indicators(&self, canvas: &mut sdl2::render::Canvas<sdl2::video::Window>) -> Result<(), String> {
        for car in &self.cars {
            if car.active {
                let flipped_y = 1000.0 - car.pos.1;
                
                if car.is_colliding {
                    // Draw red circle for collision
                    canvas.set_draw_color(Color::RGBA(255, 0, 0, 150));
                    // Draw circle around car
                    self.draw_circle(canvas, car.pos.0 as i32, flipped_y as i32, COLLISION_RADIUS as i32)?;
                } else if car.is_near_miss {
                    // Draw yellow circle for near-miss
                    canvas.set_draw_color(Color::RGBA(255, 255, 0, 150));
                    self.draw_circle(canvas, car.pos.0 as i32, flipped_y as i32, NEAR_MISS_RADIUS as i32)?;
                }
            }
        }
        Ok(())
    }
    
    fn draw_circle(&self, canvas: &mut sdl2::render::Canvas<sdl2::video::Window>, center_x: i32, center_y: i32, radius: i32) -> Result<(), String> {
        for angle in 0..360 {
            let rad = (angle as f32) * std::f32::consts::PI / 180.0;
            let x = center_x + (radius as f32 * rad.cos()) as i32;
            let y = center_y + (radius as f32 * rad.sin()) as i32;
            
            if x >= 0 && x < 1000 && y >= 0 && y < 1000 {
                canvas.draw_point(sdl2::rect::Point::new(x, y))?;
            }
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