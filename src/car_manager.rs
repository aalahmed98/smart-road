// Car manager handles spawning, updating, and collision detection

use std::collections::HashMap;
use crate::car::Car;
use crate::collision::ConflictDetector;
use crate::lanes::create_directional_lanes;
use crate::path::Path;
use crate::radar::{DetectedCar, RadarSystem};
use crate::types::{CollisionStatus, Direction, Priority, WarningState};

pub struct CarManager<'a> {
    pub cars: Vec<Car>,
    pub car_texture: &'a sdl2::render::Texture<'a>,
    pub lanes: HashMap<Direction, Vec<Path>>,
    pub next_car_id: u32,
    pub max_cars: usize,
    pub total_collisions: u32,
    pub total_near_misses: u32,
    pub collision_pairs: Vec<(u32, u32)>,
    pub active_collision_pairs: Vec<(u32, u32)>,  // Track currently colliding pairs
    pub radar_system: RadarSystem,
    pub conflict_detector: ConflictDetector,
    pub show_hitboxes: bool,
    pub show_dwa_debug: bool,
    // Speed statistics
    pub min_speed: f32,
    pub max_speed: f32,
    pub total_speed_sum: f32,
    pub speed_sample_count: u32,
}

impl<'a> CarManager<'a> {
    pub fn new(car_texture: &'a sdl2::render::Texture<'a>) -> Self {
        Self {
            cars: Vec::new(),
            car_texture,
            lanes: create_directional_lanes(),
            next_car_id: 0,
            max_cars: 50,
            total_collisions: 0,
            total_near_misses: 0,
            collision_pairs: Vec::new(),
            active_collision_pairs: Vec::new(),
            radar_system: RadarSystem::new(),
            conflict_detector: ConflictDetector::new(1.0),
            show_hitboxes: false,
            show_dwa_debug: false,
            // Initialize speed statistics
            min_speed: f32::INFINITY,
            max_speed: 0.0,
            total_speed_sum: 0.0,
            speed_sample_count: 0,
        }
    }
    
    fn add_car(&mut self, car: Car) {
        if self.cars.len() < self.max_cars {
            self.cars.push(car);
        }
    }
    
    pub fn spawn_car_in_direction(&mut self, direction: Direction) {
        if self.cars.len() >= self.max_cars {
            return;
        }
        
        if let Some(lanes) = self.lanes.get(&direction) {
            let lane_index = (self.next_car_id as usize) % 3;
            let path = lanes[lane_index].clone();
            let start_pos = (path.waypoints()[0].x, path.waypoints()[0].y);
            let car = Car::new(self.next_car_id, start_pos, path, 150.0);
            self.add_car(car);
            self.next_car_id += 1;
        }
    }
    
    pub fn spawn_car_random(&mut self) {
        let directions = [Direction::North, Direction::South, Direction::East, Direction::West];
        let direction = directions[self.next_car_id as usize % 4];
        self.spawn_car_in_direction(direction);
    }
    
    pub fn update_all(&mut self, dt: f32) {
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
        
        // Update cars with RVO collision avoidance
        // Collect all car data to avoid borrow conflicts
        let all_cars_data: Vec<(u32, (f32, f32), f32, u32)> = self.cars.iter()
            .filter(|car| car.active)
            .map(|car| (car.id, car.pos, car.speed_controller.get_speed(), car.priority))
            .collect();
        
        for i in 0..self.cars.len() {
            if self.cars[i].active {
                // Multi-layer collision avoidance system
                if self.cars[i].check_emergency_braking(&all_cars_data) {
                    // Layer 1: Emergency brake takes highest priority
                    self.cars[i].apply_emergency_brake(dt);
                } else {
                    // Layer 2: Calculate RVO velocity for smooth avoidance
                    let rvo_velocity = self.cars[i].calculate_rvo_velocity_simple(dt, &all_cars_data);
                    self.cars[i].apply_rvo_velocity(rvo_velocity, dt);
                    
                    // Layer 3: Apply DWA for optimal speed selection
                    if let Some(best_speed) = self.cars[i].find_best_speed(dt, &all_cars_data) {
                        // Only apply DWA if we're in intersection
                        if self.cars[i].is_in_intersection() {
                            self.cars[i].apply_dwa_speed(&best_speed, dt);
                        }
                    }
                }
            }
        }
        
        // Check for collisions after all cars have moved
        self.check_all_collisions();
        
        // Update speed statistics
        self.update_speed_stats();
    }

    pub fn check_all_collisions(&mut self) {
        // Reset visual states first
        for car in &mut self.cars {
            car.is_colliding = false;
            car.is_near_miss = false;
        }
        
        // Clear previous collision pairs
        self.collision_pairs.clear();
        
        // Track current frame's collisions
        let mut current_collisions = Vec::new();
        let mut current_near_misses = Vec::new();
        
        for i in 0..self.cars.len() {
            for j in (i + 1)..self.cars.len() {
                let collision_status = Car::check_collision(&self.cars[i], &self.cars[j]);
                let car1_id = self.cars[i].id;
                let car2_id = self.cars[j].id;
                let pair = if car1_id < car2_id { (car1_id, car2_id) } else { (car2_id, car1_id) };
                
                match collision_status {
                    CollisionStatus::Collision => {
                        // Set visual states
                        self.cars[i].is_colliding = true;
                        self.cars[j].is_colliding = true;
                        
                        // Only count collision if this pair wasn't colliding before
                        if !self.active_collision_pairs.contains(&pair) {
                            self.cars[i].collision_count += 1;
                            self.cars[j].collision_count += 1;
                            self.total_collisions += 1;
                            self.collision_pairs.push(pair);
                            println!("New collision: Car {} and Car {}", car1_id, car2_id);
                        }
                        
                        // Track this collision for next frame
                        current_collisions.push(pair);
                    }
                    CollisionStatus::NearMiss => {
                        // Set visual states
                        self.cars[i].is_near_miss = true;
                        self.cars[j].is_near_miss = true;
                        
                        // Only count near miss if this pair wasn't in near miss before
                        if !current_near_misses.contains(&pair) {
                            self.cars[i].near_miss_count += 1;
                            self.cars[j].near_miss_count += 1;
                            self.total_near_misses += 1;
                        }
                        
                        // Track this near miss for next frame
                        current_near_misses.push(pair);
                    }
                    CollisionStatus::None => {
                        // Cars are no longer colliding - remove from active pairs if they were
                        if let Some(pos) = self.active_collision_pairs.iter().position(|&x| x == pair) {
                            self.active_collision_pairs.remove(pos);
                            println!("Collision ended: Car {} and Car {}", car1_id, car2_id);
                        }
                    }
                }
            }
        }
        
        // Update active collision pairs for next frame
        self.active_collision_pairs = current_collisions;
    }
    
    pub fn get_stats(&self) -> (u32, u32, usize, u32) {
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
    
    pub fn toggle_hitboxes(&mut self) {
        self.show_hitboxes = !self.show_hitboxes;
    }
    
    pub fn toggle_dwa_debug(&mut self) {
        self.show_dwa_debug = !self.show_dwa_debug;
    }
    
    // Update speed statistics
    fn update_speed_stats(&mut self) {
        for car in &self.cars {
            if car.active {
                let speed = car.speed_controller.get_speed();
                self.min_speed = self.min_speed.min(speed);
                self.max_speed = self.max_speed.max(speed);
                self.total_speed_sum += speed;
                self.speed_sample_count += 1;
            }
        }
    }
    
    // Get current speed statistics
    pub fn get_speed_stats(&self) -> (f32, f32, f32) {
        let avg_speed = if self.speed_sample_count > 0 {
            self.total_speed_sum / self.speed_sample_count as f32
        } else {
            0.0
        };
        (self.min_speed, self.max_speed, avg_speed)
    }
}

