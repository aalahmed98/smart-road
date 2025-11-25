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
    // Speed statistics
    pub min_speed: f32,
    pub max_speed: f32,
    pub total_speed_sum: f32,
    pub speed_sample_count: u32,
    // Crossing time statistics
    pub min_crossing_time: f32,
    pub max_crossing_time: f32,
    // Intersection capacity management
    pub intersection_capacity: usize,
	// Spawn rate limiting
	pub last_spawn_instant: Option<std::time::Instant>,
	pub min_spawn_interval: std::time::Duration,
	// Conflict resolution: track which car is currently allowed to proceed
	pub active_priority_car: Option<u32>, // Car ID that's currently allowed to proceed
	// Deadlock detection and resolution
	pub priority_boost_flip_count: u32, // Count of times priority car lost/gained boost
	pub last_priority_car: Option<u32>, // Last priority car to track flips
	pub deadlock_detected: bool, // True when deadlock is detected
	// Entry rate limiting
	pub last_entry_time: Option<f32>, // Time when last car entered intersection (game time, not system time)
	pub game_time: f32, // Accumulated game time (dt summed)
}

impl<'a> CarManager<'a> {
    // Entry rate limiting: minimum time (in seconds) between cars entering the intersection
    const ENTRY_RATE_LIMIT_SECONDS: f32 = 0.05;
    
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
            // Initialize speed statistics
            min_speed: f32::INFINITY,
            max_speed: 0.0,
            total_speed_sum: 0.0,
            speed_sample_count: 0,
            // Initialize crossing time statistics
            min_crossing_time: f32::INFINITY,
            max_crossing_time: 0.0,
            // Intersection capacity management
            intersection_capacity: 4,
			// Spawn rate limiting
			last_spawn_instant: None,
			min_spawn_interval: std::time::Duration::from_millis(333), // 4 cars per second
			// Conflict resolution: track which car is currently allowed to proceed
			active_priority_car: None,
			// Deadlock detection and resolution
			priority_boost_flip_count: 0,
			last_priority_car: None,
			deadlock_detected: false,
			// Entry rate limiting
			last_entry_time: None,
			game_time: 0.0,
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

		// Enforce global spawn rate limit (max 2 per second)
		let now = std::time::Instant::now();
		if let Some(last) = self.last_spawn_instant {
			if now.duration_since(last) < self.min_spawn_interval {
				return;
			}
		}
        
        if let Some(lanes) = self.lanes.get(&direction) {
            let lane_index = (self.next_car_id as usize) % 3;
            let path = lanes[lane_index].clone();
            let start_pos = (path.waypoints()[0].x, path.waypoints()[0].y);
            // Use 100.0 to match v_max in SpeedController (was 150.0 which exceeded v_max causing issues)
            let car = Car::new(self.next_car_id, start_pos, path, 100.0);
			println!("Spawned car {} at pos ({:.1}, {:.1}) in direction {:?}", self.next_car_id, start_pos.0, start_pos.1, direction);
			self.add_car(car);
			self.last_spawn_instant = Some(now);
            self.next_car_id += 1;
        }
    }
    
	pub fn spawn_car_random(&mut self) {
        let directions = [Direction::North, Direction::South, Direction::East, Direction::West];
        let direction = directions[self.next_car_id as usize % 4];
        self.spawn_car_in_direction(direction);
    }
    
    pub fn update_all(&mut self, dt: f32) {
        self.cars.retain(|car| car.active);
        
        // Update game time (accumulated dt)
        self.game_time += dt;
        
        // Track intersection entry times and when cars have passed through
        for car in &mut self.cars {
            if car.active {
                if self.radar_system.is_in_intersection(car.pos) {
                    if car.intersection_entry_time == 0.0 {
                        // Car just entered intersection - record entry time (use game time, not system time)
                        car.intersection_entry_time = self.game_time;
                        car.has_passed_intersection = false;
                        // Record entry time for rate limiting
                        self.last_entry_time = Some(self.game_time);
                        println!("ENTRY: Car {} entered intersection at game time {:.2}s", car.id, self.game_time);
                    }
                } else if car.intersection_entry_time > 0.0 {
                    // Car just exited intersection - calculate crossing time
                    let crossing_time = self.game_time - car.intersection_entry_time;
                    if crossing_time > 0.0 {
                        // Update min and max crossing times
                        self.min_crossing_time = self.min_crossing_time.min(crossing_time);
                        self.max_crossing_time = self.max_crossing_time.max(crossing_time);
                        println!("EXIT: Car {} exited intersection after {:.2}s", car.id, crossing_time);
                    }
                    
                    if !car.has_passed_intersection {
                        car.has_passed_intersection = true;
                    }
                    car.intersection_entry_time = 0.0;
                    
                    if Some(car.id) == self.active_priority_car {
                        self.active_priority_car = None;
                    }
                    
                    if car.is_yielding {
                        car.is_yielding = false;
                        car.warning_state = WarningState::None;
                        car.conflict_distance = f32::INFINITY;
                    }
                    
                    if car.has_priority_boost {
                        car.has_priority_boost = false;
                        car.speed_controller.v_max = 100.0;
                        car.speed_controller.v_target = car.speed_controller.v_target.min(100.0);
                        println!("PRIORITY BOOST REMOVED: Car {} lost boost (left intersection)", car.id);
                    }
                    
                    if car.has_predictive_adjustment {
                        car.has_predictive_adjustment = false;
                        car.speed_controller.v_target = 100.0;
                        println!("PREDICTIVE ADJUSTMENT RESET: Car {} reset to normal speed (left intersection)", car.id);
                    }
                }
            }
        }
        
        self.radar_system.detect_cars(&self.cars);
        
        let conflicts = self.radar_system.detect_conflicts(self.conflict_detector.prediction_time);
        self.resolve_conflicts(conflicts);
        
        self.apply_predictive_speed_adjustments(dt);
        self.detect_and_resolve_emergency_conflicts();
        
        // Collect car data for collision avoidance (exclude cars that passed through)
        let all_cars_data: Vec<(u32, (f32, f32), f32, u32)> = self.cars.iter()
            .filter(|car| car.active && !car.has_passed_intersection)
            .map(|car| (car.id, car.pos, car.speed_controller.get_speed(), car.priority))
            .collect();

        // Emergency stop for low-priority cars with red warning inside intersection
        let mut hard_stopped: Vec<bool> = vec![false; self.cars.len()];
        for i in 0..self.cars.len() {
            if self.cars[i].active
                && self.cars[i].is_in_intersection()
                && self.cars[i].is_yielding
                && matches!(self.cars[i].warning_state, WarningState::Red)
            {
                hard_stopped[i] = true;
            }
        }

        // 2) Propagate stop to cars that are aligned and behind a stopped car (queueing)
        // Iterate until stable to allow multi-car chains
        let mut changed = true;
        while changed {
            changed = false;
            for i in 0..self.cars.len() {
                if !self.cars[i].active || hard_stopped[i] || !self.cars[i].is_in_intersection() {
                    continue;
                }
                // If any hard-stopped car is ahead and aligned within threshold, stop this car too
                let mut should_stop = false;
                for j in 0..self.cars.len() {
                    if i == j || !hard_stopped[j] || !self.cars[j].active { continue; }
                    if !self.are_cars_aligned(&self.cars[i], &self.cars[j]) { continue; }
                    let sep = self.calculate_car_separation(&self.cars[i], &self.cars[j]);
                    if sep > 0.0 && sep < 150.0 { // ahead and close
                        should_stop = true;
                        break;
                    }
                }
                if should_stop {
                    hard_stopped[i] = true;
                    changed = true;
                }
            }
        }
        
        // KICKSTART: Detect genuinely stuck cars (rare with universal spacing)
        // Only kickstart if stopped AND no car ahead in lane
        for i in 0..self.cars.len() {
            if self.cars[i].active && !hard_stopped[i] {
                let speed = self.cars[i].speed_controller.get_speed();
                let v_target = self.cars[i].speed_controller.v_target;
                
                // If car is completely stopped for no apparent reason
                if speed < 1.0 && v_target < 1.0 && !self.cars[i].is_in_intersection() {
                    // Check if there's actually a car ahead blocking
                    let mut has_car_ahead = false;
                    for j in 0..self.cars.len() {
                        if i != j && self.cars[j].active && !self.cars[j].has_passed_intersection {
                            if self.are_cars_aligned(&self.cars[i], &self.cars[j]) {
                                let separation = self.calculate_car_separation(&self.cars[i], &self.cars[j]);
                                if separation > 0.0 && separation < 300.0 {
                                    has_car_ahead = true;
                                    break;
                                }
                            }
                        }
                    }
                    
                    // Only kickstart if NO car ahead (genuine deadlock/bug)
                    if !has_car_ahead {
                        let distance_to_intersection = self.radar_system.calculate_distance_to_conflict(self.cars[i].pos);
                        if distance_to_intersection > 200.0 {
                            //     self.cars[i].id, self.cars[i].pos.0, self.cars[i].pos.1);
                            self.cars[i].speed_controller.v_target = self.cars[i].speed_controller.v_max;
                            self.cars[i].speed_controller.current_speed = 20.0;
                        }
                    }
                }
            }
        }
        
        // OPTION 3: Force hard-stopped cars to clear if they're blocking a priority car
        // Check if any priority car is blocked by a hard-stopped car
        for i in 0..self.cars.len() {
            if !self.cars[i].active || !self.cars[i].is_in_intersection() {
                continue;
            }
            
            // Check if this is the active priority car
            let is_priority_car = Some(self.cars[i].id) == self.active_priority_car;
            
            if is_priority_car && !hard_stopped[i] {
                // Priority car - check if blocked by hard-stopped car
                // Get priority car's direction
                let priority_car_dir = if let Some(target) = self.cars[i].path.get_current_target() {
                    let dx = target.x - self.cars[i].pos.0;
                    let dy = target.y - self.cars[i].pos.1;
                    let dist = (dx * dx + dy * dy).sqrt();
                    if dist > 0.1 {
                        Some((dx / dist, dy / dist))
                    } else {
                        None
                    }
                } else {
                    None
                };
                
                if let Some(priority_dir) = priority_car_dir {
                    for j in 0..self.cars.len() {
                        if i == j || !self.cars[j].active || !hard_stopped[j] {
                            continue;
                        }
                        
                        // Calculate distance and direction to hard-stopped car
                        let dx = self.cars[j].pos.0 - self.cars[i].pos.0;
                        let dy = self.cars[j].pos.1 - self.cars[i].pos.1;
                        let distance = (dx * dx + dy * dy).sqrt();
                        
                        if distance < 0.1 {
                            continue; // Same position
                        }
                        
                        let to_blocking_car = (dx / distance, dy / distance);
                        
                        // Check if hard-stopped car is in priority car's forward path
                        // Use dot product to check if blocking car is ahead (within 90 degrees)
                        let _dot = priority_dir.0 * to_blocking_car.0 + priority_dir.1 * to_blocking_car.1;
                        
                        // CRITICAL FIX: Only clear cars that are in the SAME LANE (aligned)
                        // For crossing paths, clearing the car makes it move toward the priority car (collision!)
                        // Check if cars are aligned (same path) - this handles same-lane blocking
                        let is_aligned_and_blocking = self.are_cars_aligned(&self.cars[i], &self.cars[j]) 
                            && self.calculate_car_separation(&self.cars[i], &self.cars[j]) > 0.0 
                            && self.calculate_car_separation(&self.cars[i], &self.cars[j]) < 100.0;
                        
                        // ONLY clear if cars are aligned (same lane)
                        // Do NOT clear for crossing paths (high dot product but not aligned)
                        if is_aligned_and_blocking {
                            // Force the hard-stopped car to clear by allowing it to proceed
                            println!("PRIORITY CLEARANCE: Car {} (hard-stopped) blocking priority Car {} (distance: {:.1}px, same lane)",
                                self.cars[j].id, self.cars[i].id, distance);
                            hard_stopped[j] = false; // Remove from hard-stopped list
                            self.cars[j].is_yielding = false; // Clear yield status
                            self.cars[j].warning_state = WarningState::None; // Clear warning
                            self.cars[j].speed_controller.v_target = self.cars[j].speed_controller.v_max; // Resume speed
                        }
                        // For crossing paths: car stays hard-stopped until priority car clears
                    }
                }
            }
        }
        
        // Track how many cars have entered the intersection this frame
        // This prevents multiple cars from entering simultaneously
        let mut cars_entered_this_frame = 0;
        let mut cars_resumed_this_frame = 0;
        
        // Calculate time since last entry ONCE per frame (use game time, not system time)
        let time_since_last_entry = if let Some(last_time) = self.last_entry_time {
            let diff = self.game_time - last_time;
            diff.max(0.0)
        } else {
            // No previous entry - allow first car to enter
            Self::ENTRY_RATE_LIMIT_SECONDS
        };
        let rate_limit_passed = time_since_last_entry >= Self::ENTRY_RATE_LIMIT_SECONDS;
        
        for i in 0..self.cars.len() {
            if self.cars[i].active {
                if hard_stopped[i] {
                    self.cars[i].speed_controller.v_target = 0.0;
                    self.cars[i].speed_controller.update(dt);
                    continue;
                }
                if self.cars[i].has_passed_intersection {
                    self.cars[i].speed_controller.v_target = self.cars[i].speed_controller.v_max;
                    self.cars[i].update(dt);
                } else {
                    // Recalculate intersection count dynamically
                    let current_count = self.cars.iter()
                        .filter(|car| {
                            car.active 
                            && car.is_in_intersection() 
                            && !car.has_passed_intersection
                        })
                        .count();
                    let intersection_full = current_count >= self.intersection_capacity;
                    
                    // Find oldest car waiting to enter (first-come-first-served)
                    let is_approaching = !self.cars[i].has_passed_intersection 
                        && !self.cars[i].is_in_intersection() 
                        && self.is_approaching_intersection(&self.cars[i]);
                    
                    let is_oldest_waiting = if is_approaching {
                        // Check if this is the oldest car waiting
                        let this_car_id = self.cars[i].id;
                        let mut is_oldest = true;
                        for j in 0..self.cars.len() {
                            if i != j && self.cars[j].active 
                                && !self.cars[j].has_passed_intersection 
                                && !self.cars[j].is_in_intersection()
                                && self.is_approaching_intersection(&self.cars[j]) {
                                // Compare IDs - lower ID = older car
                                if self.cars[j].id < this_car_id {
                                    is_oldest = false;
                                    break;
                                }
                            }
                        }
                        is_oldest
                    } else {
                        false
                    };
                    
                    // Check if entry should be blocked
                    let entry_blocked = self.should_block_entry(self.cars[i].id);
                    
                    // Block entry if: capacity full OR rate limit not passed OR not oldest waiting OR entry blocked
                    let is_approaching_and_blocked = is_approaching 
                        && (intersection_full || !rate_limit_passed || !is_oldest_waiting || entry_blocked);
                    
                    if is_approaching_and_blocked {
                        // Car is approaching intersection but blocked - stop it
                        // Only log details for first car to reduce spam (once per second)
                        static mut LAST_LOG_GAME_TIME: f32 = 0.0;
                        unsafe {
                            if (i == 0 || self.cars[i].id <= 2) && !rate_limit_passed && (self.game_time - LAST_LOG_GAME_TIME >= 1.0) {
                                println!("ENTRY BLOCKED: Car {} - rate_limit: {}, oldest: {}, capacity_full: {}, entry_blocked: {}, time_since: {:.2}s, game_time: {:.2}s, last_entry: {:?}", 
                                    self.cars[i].id, rate_limit_passed, is_oldest_waiting, intersection_full, entry_blocked, 
                                    time_since_last_entry, self.game_time, self.last_entry_time);
                                LAST_LOG_GAME_TIME = self.game_time;
                            }
                        }
                        self.cars[i].speed_controller.v_target = 0.0;
                        self.cars[i].speed_controller.update(dt);
                    } else {
                        // Car can proceed - ensure it's not stopped
                        if is_approaching {
                            // Car is approaching and not blocked - allow it to proceed
                            if self.cars[i].speed_controller.v_target == 0.0 {
                                // Car was stopped but can now proceed - resume it
                                println!("RESUMING: Car {} can now proceed (rate limit passed, oldest, capacity available)", self.cars[i].id);
                                self.cars[i].speed_controller.v_target = self.cars[i].speed_controller.v_max;
                            }
                        }
                        
                        // Check if car was stopped due to intersection capacity or rate limit
                        let was_stopped = self.cars[i].speed_controller.v_target == 0.0 
                            && self.is_approaching_intersection(&self.cars[i])
                            && !self.cars[i].is_in_intersection();
                        
                        if was_stopped {
                            // CRITICAL FIX: Check if this car would enter the intersection this frame
                            // and if allowing it would exceed capacity
                            let would_enter_this_frame = if let Some(target) = self.cars[i].path.get_current_target() {
                                let dx = target.x - self.cars[i].pos.0;
                                let dy = target.y - self.cars[i].pos.1;
                                let distance = (dx * dx + dy * dy).sqrt();
                                if distance > 0.0 {
                                    let speed = self.cars[i].speed_controller.get_speed();
                                    let move_distance = speed * dt;
                                    let move_ratio = (move_distance / distance).min(1.0);
                                    
                                    let new_x = self.cars[i].pos.0 + dx * move_ratio;
                                    let new_y = self.cars[i].pos.1 + dy * move_ratio;
                                    
                                    let intersection_min_x = 325.0;
                                    let intersection_max_x = 675.0;
                                    let intersection_min_y = 360.0;
                                    let intersection_max_y = 700.0;
                                    
                                    new_x >= intersection_min_x && new_x <= intersection_max_x &&
                                    new_y >= intersection_min_y && new_y <= intersection_max_y
                                } else {
                                    false
                                }
                            } else {
                                false
                            };
                            
                            // Only resume if:
                            // 1. ENTRY_RATE_LIMIT_SECONDS have passed since last entry (rate_limit_passed)
                            // 2. This is the oldest car waiting (is_oldest_waiting)
                            // 3. There's space in the intersection (current_count < capacity)
                            // 4. Allowing this car wouldn't exceed capacity (current_count + cars_entered_this_frame < capacity)
                            let is_active_priority = Some(self.cars[i].id) == self.active_priority_car;
                            let can_enter = rate_limit_passed 
                                && is_oldest_waiting
                                && current_count < self.intersection_capacity 
                                && (current_count + cars_entered_this_frame < self.intersection_capacity || is_active_priority);
                            
                            if can_enter && would_enter_this_frame {
                                // This car would enter - increment counter
                                cars_entered_this_frame += 1;
                                //     self.cars[i].id, 
                                //     current_count, 
                                //     self.intersection_capacity,
                                //     cars_entered_this_frame);
                                self.cars[i].speed_controller.v_target = self.cars[i].speed_controller.v_max;
                            } else if !can_enter {
                                // Still full or would exceed capacity - don't resume
                                // if would_enter_this_frame {
                                //     println!("CAPACITY ENFORCEMENT: Car {} blocked from entering (current: {}, entries this frame: {}, capacity: {})", 
                                //         self.cars[i].id, current_count, cars_entered_this_frame, self.intersection_capacity);
                                // }
                                // Keep car stopped
                                self.cars[i].speed_controller.v_target = 0.0;
                                self.cars[i].speed_controller.update(dt);
                                continue;
                            } else {
                                // Car wouldn't enter this frame, but space is available
                                // Re-check with TARGET speed (v_max) to ensure it really won't enter
                                let would_enter_with_target_speed = if let Some(target) = self.cars[i].path.get_current_target() {
                                    let dx = target.x - self.cars[i].pos.0;
                                    let dy = target.y - self.cars[i].pos.1;
                                    let distance = (dx * dx + dy * dy).sqrt();
                                    if distance > 0.0 {
                                        let target_speed = self.cars[i].speed_controller.v_max; // Use target speed, not current
                                        let move_distance = target_speed * dt;
                                        let move_ratio = (move_distance / distance).min(1.0);
                                        
                                        let new_x = self.cars[i].pos.0 + dx * move_ratio;
                                        let new_y = self.cars[i].pos.1 + dy * move_ratio;
                                        
                                        let intersection_min_x = 325.0;
                                        let intersection_max_x = 675.0;
                                        let intersection_min_y = 360.0;
                                        let intersection_max_y = 700.0;
                                        
                                        new_x >= intersection_min_x && new_x <= intersection_max_x &&
                                        new_y >= intersection_min_y && new_y <= intersection_max_y
                                    } else {
                                        false
                                    }
                                } else {
                                    false
                                };
                                
                                // Only resume if it REALLY won't enter this frame even with target speed
                                // AND we haven't already resumed any cars this frame (only ONE car can resume per frame)
                                // AND rate limit passed (if approaching)
                                if !would_enter_with_target_speed && cars_resumed_this_frame == 0 {
                                    // Check rate limit if approaching
                                    if is_approaching && !rate_limit_passed {
                                        // Approaching but rate limit not passed - keep stopped
                                        self.cars[i].speed_controller.v_target = 0.0;
                                        self.cars[i].speed_controller.update(dt);
                                        continue;
                                    }
                                    // Safe to resume - won't enter this frame and no other cars resumed
                                    cars_resumed_this_frame += 1;
                                    self.cars[i].speed_controller.v_target = self.cars[i].speed_controller.v_max;
                                } else if would_enter_with_target_speed {
                                    // Would enter with target speed - check rate limit and queue position
                                    if rate_limit_passed && is_oldest_waiting 
                                        && (current_count + cars_entered_this_frame < self.intersection_capacity || is_active_priority) {
                                        cars_entered_this_frame += 1;
                                        self.cars[i].speed_controller.v_target = self.cars[i].speed_controller.v_max;
                                    } else {
                                        // Rate limit not passed, not oldest, or would exceed capacity - keep stopped
                                        self.cars[i].speed_controller.v_target = 0.0;
                                        self.cars[i].speed_controller.update(dt);
                                        continue;
                                    }
                                } else {
                                    // Another car already entered/resumed this frame - don't resume to prevent multiple entries
                                    // let reason = if cars_entered_this_frame > 0 {
                                    //     format!("another car already entered this frame, entries: {}", cars_entered_this_frame)
                                    // } else {
                                    //     format!("another car already resumed this frame, resumed: {}", cars_resumed_this_frame)
                                    // };
                                    //     self.cars[i].id, reason);
                                    self.cars[i].speed_controller.v_target = 0.0;
                                    self.cars[i].speed_controller.update(dt);
                                    continue;
                                }
                            }
                        }
                        
                        // Update emergency override timer
                        if self.cars[i].emergency_override_active {
                            self.cars[i].emergency_override_timer -= dt;
                            if self.cars[i].emergency_override_timer <= 0.0 {
                                self.cars[i].emergency_override_active = false;
                                self.cars[i].emergency_override_timer = 0.0;
                                println!("EMERGENCY OVERRIDE EXPIRED: Car {} no longer has override", self.cars[i].id);
                            }
                        }
                        
                        // PHASE I: Multi-Layer Hybrid Integration System
                        // Special case: Car was just resumed - use normal update to get it moving
                        if was_stopped {
                            self.cars[i].update(dt);
                        } else {
                            // Layer 1: Emergency brake takes ABSOLUTE HIGHEST PRIORITY
                            // Checks for imminent collision (TTC < 1.0s) both inside and approaching intersection
                            if self.cars[i].check_emergency_braking(&all_cars_data) {
                                // CRITICAL FIX: If this is the active priority car and it's braking for a stopped car,
                                // check if that stopped car is yielding. If so, don't stop completely - just slow down.
                                let is_priority_car = Some(self.cars[i].id) == self.active_priority_car;
                                let is_braking_for_stopped = self.cars[i].is_stopped_car_ahead;
                                
                                if is_priority_car && is_braking_for_stopped {
                                    // Priority car braking for stopped car - check ALL cars causing the brake
                                    // CRITICAL: Only override if ALL cars causing the brake are stopped yielding cars
                                    // If ANY car is moving or not yielding, we must brake normally
                                    let mut should_override_brake = true; // Start optimistic - assume we can override
                                    let mut found_stopped_yielding_car = false;
                                    
                                    // Get priority car's direction for path checks
                                    let priority_dir = if let Some(target) = self.cars[i].path.get_current_target() {
                                        let dx = target.x - self.cars[i].pos.0;
                                        let dy = target.y - self.cars[i].pos.1;
                                        let dist = (dx * dx + dy * dy).sqrt();
                                        if dist > 0.1 {
                                            Some((dx / dist, dy / dist))
                                        } else {
                                            None
                                        }
                                    } else {
                                        None
                                    };
                                    
                                    // Check ALL cars that could be causing the emergency brake
                                    // (within detection range and in path)
                                    for other_car in &self.cars {
                                        if other_car.id == self.cars[i].id || !other_car.active {
                                            continue;
                                        }
                                        
                                        let dx = other_car.pos.0 - self.cars[i].pos.0;
                                        let dy = other_car.pos.1 - self.cars[i].pos.1;
                                        let distance = (dx * dx + dy * dy).sqrt();
                                        
                                        // CRITICAL SAFETY CHECK: If any car is within collision distance (30px),
                                        // NEVER override the emergency brake - this prevents collisions
                                        if distance < 30.0 {
                                            should_override_brake = false;
                                            break;
                                        }
                                        
                                        // Check if this car is in the emergency brake detection range
                                        if distance < 150.0 {
                                            // Check if it's in the priority car's forward path
                                            let in_path = if let Some(priority_dir) = priority_dir {
                                                let to_other = (dx / distance, dy / distance);
                                                let dot = priority_dir.0 * to_other.0 + priority_dir.1 * to_other.1;
                                                dot > 0.3 // Within ~72 degrees
                                            } else {
                                                false
                                            };
                                            
                                            if in_path {
                                                let other_speed = other_car.speed_controller.get_speed();
                                                let other_priority = other_car.priority;
                                                
                                                // Check if this car would cause emergency brake
                                                // (stopped car OR lower priority moving car)
                                                let would_cause_brake = (other_speed < 1.0 && distance < 120.0) 
                                                    || (other_priority < self.cars[i].priority && distance < 150.0);
                                                
                                                if would_cause_brake {
                                                    // This car is causing the brake - check if it's safe to override
                                                    // Only safe if: stopped AND yielding
                                                    if other_speed < 1.0 && other_car.is_yielding {
                                                        // This is a stopped yielding car - safe to override for this car
                                                        found_stopped_yielding_car = true;
                                                    } else {
                                                        // This car is either moving OR not yielding - CANNOT override
                                                        should_override_brake = false;
                                                        break;
                                                    }
                                                } else {
                                                    // CRITICAL: This car wouldn't normally cause brake (higher priority or moving)
                                                    // BUT if it's very close (< 60px), it could still collide - don't override
                                                    // This prevents collisions with cars that have higher priority but are still in the way
                                                    if distance < 60.0 {
                                                        // Car is very close - even if it wouldn't normally cause brake,
                                                        // we shouldn't override emergency brake when so close to any car
                                                        should_override_brake = false;
                                                        break;
                                                    }
                                                }
                                            }
                                        }
                                    }
                                    
                                    // Only override if we found at least one stopped yielding car AND no problematic cars were found
                                    // (should_override_brake is already false if we found problematic cars)
                                    if !found_stopped_yielding_car {
                                        // No stopped yielding cars found - cannot override
                                        should_override_brake = false;
                                    }
                                    
                                    if should_override_brake {
                                        // Priority car should proceed - don't emergency brake, just slow down slightly
                                        // This allows priority car to move past yielding cars
                                        self.cars[i].speed_controller.v_target = self.cars[i].speed_controller.v_max * 0.7; // 70% speed
                                        self.cars[i].speed_controller.update(dt);
                                        
                                        // Move the car at the reduced speed (similar to emergency brake movement)
                                        if let Some(target) = self.cars[i].path.get_current_target() {
                                            let dx = target.x - self.cars[i].pos.0;
                                            let dy = target.y - self.cars[i].pos.1;
                                            let distance = (dx * dx + dy * dy).sqrt();
                                            
                                            if distance > 5.0 {
                                                let move_distance = self.cars[i].speed_controller.get_speed() * dt;
                                                let move_ratio = (move_distance / distance).min(1.0);
                                                
                                                self.cars[i].pos.0 += dx * move_ratio;
                                                self.cars[i].pos.1 += dy * move_ratio;
                                            }
                                        }
                                        // Skip the rest of the update loop for this car (already moved)
                                        continue;
                                    } else {
                                        // Normal emergency brake
                                        self.cars[i].apply_emergency_brake(dt);
                                    }
                                } else {
                                    // Normal emergency brake for non-priority cars
                                    self.cars[i].apply_emergency_brake(dt);
                                }
                            } else {
                                // Layer 2: UNIVERSAL SAFE SPACING - applies to ALL cars at ALL times
                                let mut spacing_applied = false;
                                if !self.cars[i].is_in_intersection() {
                                    // Recalculate count for spacing check (dynamic)
                                    // OPTION 3: Count ALL cars (including hard-stopped) to prevent >4 cars
                                    let current_count = self.cars.iter()
                                        .filter(|car| {
                                            car.active 
                                                && car.is_in_intersection() 
                                                && !car.has_passed_intersection
                                        })
                                        .count();
                                    // Apply spacing to ALL cars not in intersection (including those at spawn)
                                    self.apply_safe_spacing(i, dt, current_count);
                                    spacing_applied = true;
                                }
                                
                                // Layer 3: Warning-based yield (from conflict resolution) if not overriding
                                if !spacing_applied {
                                    // Extract target position first to avoid borrow conflicts
                                    let target_pos = self.cars[i].path.get_current_target().map(|t| (t.x, t.y));
                                    let warning_state = self.cars[i].warning_state;
                                    
                                    // CRITICAL FIX: Inside intersection, only update speed, don't move
                                    // Movement is handled by RVO/DWA (Layer 4-5) to avoid double movement
                                    if self.cars[i].is_in_intersection() {
                                        // Inside intersection - only update speed, RVO/DWA will handle movement
                                        if !self.cars[i].is_yielding {
                                            // Priority car inside intersection: ensure full speed
                                            self.cars[i].speed_controller.v_target = self.cars[i].speed_controller.v_max;
                                            self.cars[i].speed_controller.update(dt);
                                        } else {
                                            self.cars[i].speed_controller.update_with_yield(dt, warning_state);
                                        }
                                        // DO NOT MOVE HERE - RVO/DWA will handle movement
                                    } else {
                                        // Outside intersection - check capacity before allowing entry
                                        // OPTION 3: Count ALL cars (including hard-stopped) to prevent >4 cars
                                        let current_count = self.cars.iter()
                                            .filter(|car| {
                                                car.active 
                                                    && car.is_in_intersection() 
                                                    && !car.has_passed_intersection
                                            })
                                            .count();
                                        
                                        // Check if this movement would take car into intersection
                                        if let Some((tx, ty)) = target_pos {
                                            let dx = tx - self.cars[i].pos.0;
                                            let dy = ty - self.cars[i].pos.1;
                                            let distance = (dx * dx + dy * dy).sqrt();
                                            
                                            if distance > 5.0 {
                                                let move_distance = self.cars[i].speed_controller.get_speed() * dt;
                                                let move_ratio = (move_distance / distance).min(1.0);
                                                
                                                let new_x = self.cars[i].pos.0 + dx * move_ratio;
                                                let new_y = self.cars[i].pos.1 + dy * move_ratio;
                                                
                                                // Check if new position would be inside intersection
                                                let intersection_min_x = 325.0;
                                                let intersection_max_x = 675.0;
                                                let intersection_min_y = 360.0;
                                                let intersection_max_y = 700.0;
                                                
                                                let would_enter = new_x >= intersection_min_x && new_x <= intersection_max_x &&
                                                    new_y >= intersection_min_y && new_y <= intersection_max_y;
                                                
                                                // Block entry if capacity would be exceeded (unless active priority car)
                                                let is_active_priority = Some(self.cars[i].id) == self.active_priority_car;
                                                if would_enter && current_count + cars_entered_this_frame >= self.intersection_capacity && !is_active_priority {
                                                    // Would exceed capacity - stop before entering
                                                    self.cars[i].speed_controller.v_target = 0.0;
                                                    self.cars[i].speed_controller.update(dt);
                                                } else {
                                                    // Safe to move
                                                    if would_enter {
                                                        cars_entered_this_frame += 1;
                                                    }
                                                    self.cars[i].speed_controller.update_with_yield(dt, warning_state);
                                                    let move_distance = self.cars[i].speed_controller.get_speed() * dt;
                                                    let move_ratio = (move_distance / distance).min(1.0);
                                                    self.cars[i].pos.0 += dx * move_ratio;
                                                    self.cars[i].pos.1 += dy * move_ratio;
                                                }
                                            }
                                        }
                                    }
                                }
                                
                                // Layer 4: RVO velocity for smooth avoidance (only inside intersection)
                                if self.cars[i].is_in_intersection() {
                                    // CRITICAL SAFETY CHECK: If this is a priority car, check if there are yielding cars too close
                                    // This prevents collisions when priority car gets boost but yielding car is still in intersection
                                    let is_priority_car = Some(self.cars[i].id) == self.active_priority_car;
                                    let mut yielding_car_too_close = false;
                                    
                                    if is_priority_car {
                                        for other_car in &self.cars {
                                            if other_car.id == self.cars[i].id || !other_car.active {
                                                continue;
                                            }
                                            if !other_car.is_in_intersection() || !other_car.is_yielding {
                                                continue;
                                            }
                                            
                                            let dx = other_car.pos.0 - self.cars[i].pos.0;
                                            let dy = other_car.pos.1 - self.cars[i].pos.1;
                                            let distance = (dx * dx + dy * dy).sqrt();
                                            
                                            // If yielding car is within 50px (collision radius is 30px), stop priority car
                                            if distance < 50.0 {
                                                yielding_car_too_close = true;
                                                break;
                                            }
                                        }
                                    }
                                    
                                    if yielding_car_too_close {
                                        // Yielding car too close - stop priority car to prevent collision
                                        self.cars[i].speed_controller.v_target = 0.0;
                                        self.cars[i].speed_controller.update(dt);
                                        // Don't apply RVO/DWA - car is stopped
                                        continue;
                                    }
                                    
                                    // If car has priority and no yield, keep its speed target at max to avoid lingering slowdowns
                                    if !self.cars[i].is_yielding && matches!(self.cars[i].warning_state, WarningState::None) {
                                        self.cars[i].speed_controller.v_target = self.cars[i].speed_controller.v_max;
                                    }
                                    let rvo_velocity = self.cars[i].calculate_rvo_velocity_simple(dt, &all_cars_data);
                                    self.cars[i].apply_rvo_velocity(rvo_velocity, dt);
                                    
                                    // Layer 5: DWA for optimal speed selection
                                    if let Some(best_speed) = self.cars[i].find_best_speed(dt, &all_cars_data) {
                                        self.cars[i].apply_dwa_speed(&best_speed, dt);
                                    }
                                } else if spacing_applied {
                                    // Spacing was applied - move the car based on its speed (set by spacing logic)
                                    // Note: apply_safe_spacing already called speed_controller.update(dt)
                                    if let Some(target) = self.cars[i].path.get_current_target() {
                                        let dx = target.x - self.cars[i].pos.0;
                                        let dy = target.y - self.cars[i].pos.1;
                                        let distance = (dx * dx + dy * dy).sqrt();
                                        
                                        if distance > 5.0 {
                                            // Check capacity before allowing entry
                                            // OPTION 3: Count ALL cars (including hard-stopped) to prevent >4 cars
                                            let current_count = self.cars.iter()
                                                .filter(|car| {
                                                    car.active 
                                                        && car.is_in_intersection() 
                                                        && !car.has_passed_intersection
                                                })
                                                .count();
                                            
                                            let move_distance = self.cars[i].speed_controller.get_speed() * dt;
                                            let move_ratio = (move_distance / distance).min(1.0);
                                            
                                            let new_x = self.cars[i].pos.0 + dx * move_ratio;
                                            let new_y = self.cars[i].pos.1 + dy * move_ratio;
                                            
                                            // Check if new position would be inside intersection
                                            let intersection_min_x = 325.0;
                                            let intersection_max_x = 675.0;
                                            let intersection_min_y = 360.0;
                                            let intersection_max_y = 700.0;
                                            
                                            let would_enter = new_x >= intersection_min_x && new_x <= intersection_max_x &&
                                                new_y >= intersection_min_y && new_y <= intersection_max_y;
                                            
                                            // Block entry if capacity would be exceeded (unless active priority car)
                                            let is_active_priority = Some(self.cars[i].id) == self.active_priority_car;
                                            if would_enter && current_count + cars_entered_this_frame >= self.intersection_capacity && !is_active_priority {
                                                // Would exceed capacity - stop before entering
                                                self.cars[i].speed_controller.v_target = 0.0;
                                                self.cars[i].speed_controller.update(dt);
                                            } else {
                                                // Safe to move
                                                if would_enter {
                                                    cars_entered_this_frame += 1;
                                                }
                                                self.cars[i].pos.0 += dx * move_ratio;
                                                self.cars[i].pos.1 += dy * move_ratio;
                                                
                                                // Track distance traveled
                                                let distance_moved = move_ratio * distance;
                                                self.cars[i].distance_traveled += distance_moved;
                                            }
                                        } else {
                                            // Close to waypoint - advance to next
                                            if !self.cars[i].path.advance_to_next() {
                                                self.cars[i].active = false;
                                            }
                                        }
                                    }
                                } else {
                                    // Normal path following when no special conditions apply
                                    // Check capacity before allowing entry
                                    // OPTION 3: Count ALL cars (including hard-stopped) to prevent >4 cars
                                    if !self.cars[i].is_in_intersection() {
                                        let current_count = self.cars.iter()
                                            .filter(|car| {
                                                car.active 
                                                    && car.is_in_intersection() 
                                                    && !car.has_passed_intersection
                                            })
                                            .count();
                                        
                                        // Check if movement would enter intersection
                                        if let Some(target) = self.cars[i].path.get_current_target() {
                                            let dx = target.x - self.cars[i].pos.0;
                                            let dy = target.y - self.cars[i].pos.1;
                                            let distance = (dx * dx + dy * dy).sqrt();
                                            
                                            if distance > 5.0 {
                                                let speed = self.cars[i].speed_controller.get_speed();
                                                let move_distance = speed * dt;
                                                let move_ratio = (move_distance / distance).min(1.0);
                                                
                                                let new_x = self.cars[i].pos.0 + dx * move_ratio;
                                                let new_y = self.cars[i].pos.1 + dy * move_ratio;
                                                
                                                let intersection_min_x = 325.0;
                                                let intersection_max_x = 675.0;
                                                let intersection_min_y = 360.0;
                                                let intersection_max_y = 700.0;
                                                
                                                let would_enter = new_x >= intersection_min_x && new_x <= intersection_max_x &&
                                                    new_y >= intersection_min_y && new_y <= intersection_max_y;
                                                
                                                // Block entry if capacity would be exceeded (unless active priority car)
                                                let is_active_priority = Some(self.cars[i].id) == self.active_priority_car;
                                                if would_enter && current_count + cars_entered_this_frame >= self.intersection_capacity && !is_active_priority {
                                                    // Would exceed capacity - stop before entering
                                                    self.cars[i].speed_controller.v_target = 0.0;
                                                    self.cars[i].speed_controller.update(dt);
                                                    continue;
                                                } else if would_enter {
                                                    cars_entered_this_frame += 1;
                                                }
                                            }
                                        }
                                    }
                                    
                                    // Use the car's update method
                                    let _update_result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
                                        self.cars[i].update(dt)
                                    }));
                                    // if _update_result.is_err() {
                                    //     println!("Car {} update failed, skipping", self.cars[i].id);
                                    // }
                                }
                            }  // end of else for emergency braking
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
        
        // If no conflicts, all cars can proceed
        if conflicts.is_empty() {
            return;
        }
        
        // Build conflict graph: find all cars involved in conflicts
        let mut cars_in_conflicts: std::collections::HashSet<u32> = std::collections::HashSet::new();
        for (car1_id, car2_id) in &conflicts {
            cars_in_conflicts.insert(*car1_id);
            cars_in_conflicts.insert(*car2_id);
        }
        
        // Find cars in intersection that are in conflicts
        let mut conflicting_cars_in_intersection: Vec<(u32, u32)> = Vec::new(); // (car_id, priority)
        for car_id in &cars_in_conflicts {
            if let Some(car) = self.cars.iter().find(|c| c.id == *car_id && c.active) {
                if car.is_in_intersection() {
                    conflicting_cars_in_intersection.push((*car_id, car.priority));
                }
            }
        }
        
        //     conflicts.len(), conflicting_cars_in_intersection.len());
        // if !conflicting_cars_in_intersection.is_empty() {
        //     println!("DEBUG: Conflicting cars in intersection: {:?}", 
        //         conflicting_cars_in_intersection.iter().map(|(id, p)| format!("Car {} (p{})", id, p)).collect::<Vec<_>>());
        // }
        
        // NEW SEQUENTIAL PRIORITY RESOLUTION: For cars in intersection
        if !conflicting_cars_in_intersection.is_empty() {
            // Check if currently active car has left intersection or is no longer in conflict
            let mut active_car_still_valid = false;
            if let Some(active_id) = self.active_priority_car {
                if let Some(active_car) = self.cars.iter().find(|c| c.id == active_id && c.active) {
                    // Check if active car is still in intersection and still in conflicts
                    if active_car.is_in_intersection() && cars_in_conflicts.contains(&active_id) {
                        // Also check if active car is still in the current conflicting set
                        let still_in_current_conflicts = conflicting_cars_in_intersection.iter()
                            .any(|(id, _)| *id == active_id);
                        if still_in_current_conflicts {
                            active_car_still_valid = true;
                        } else {
                        }
                    } else {
                    }
                } else {
                }
            } else {
            }
            
            // If no active car or active car has left, find next highest priority car with clear path
            if !active_car_still_valid {
                let mut selected_car_id = None;
                
                // DEADLOCK RESOLUTION: If deadlock detected, use special evaluation
                if self.deadlock_detected {
                    println!("DEADLOCK RESOLUTION: Using deadlock resolution algorithm");
                    
                    // Evaluate all conflicting cars and select best candidate
                    let mut candidates: Vec<(u32, f32)> = Vec::new(); // (car_id, score)
                    
                    for (car_id, _priority) in &conflicting_cars_in_intersection {
                        let score = self.evaluate_car_for_deadlock_resolution(*car_id, &conflicting_cars_in_intersection);
                        if score > 0.0 {
                            candidates.push((*car_id, score));
                        }
                    }
                    
                    // Sort by score (highest first)
                    candidates.sort_by(|a, b| b.1.partial_cmp(&a.1).unwrap_or(std::cmp::Ordering::Equal));
                    
                    if !candidates.is_empty() {
                        selected_car_id = Some(candidates[0].0);
                        println!("DEADLOCK RESOLUTION: Selected Car {} (score: {:.1}) - straight={}, clear_path=true, no_collision=true", 
                            candidates[0].0, 
                            candidates[0].1,
                            self.radar_system.determine_path_type(
                                self.cars.iter().find(|c| c.id == candidates[0].0).unwrap()
                            ) == crate::types::PathType::Straight
                        );
                        
                        // Reset deadlock tracking after resolution
                        self.priority_boost_flip_count = 0;
                        self.deadlock_detected = false;
                    } else {
                        println!("DEADLOCK RESOLUTION: No valid candidates found, falling back to normal priority");
                    }
                }
                
                // NORMAL PRIORITY RESOLUTION: If no deadlock or deadlock resolution found no candidate
                if selected_car_id.is_none() {
                    // Sort by priority (lower number = higher priority)
                    conflicting_cars_in_intersection.sort_by_key(|(_, priority)| *priority);
                    
                    // Find the highest priority car (lowest priority number) that has a clear path
                    for (car_id, _priority) in &conflicting_cars_in_intersection {
                        if let Some(_car) = self.cars.iter().find(|c| c.id == *car_id && c.active) {
                            // Check if car has a clear path (simple check: not blocked by other conflicting cars)
                            let has_clear_path = self.has_clear_path_to_exit(*car_id, &conflicting_cars_in_intersection);
                            if has_clear_path {
                                selected_car_id = Some(*car_id);
                                break;
                            }
                        }
                    }
                    
                    // CRITICAL FIX: If no car was selected (all are blocked), force select the highest priority car
                    // This prevents deadlock where all cars are yielding and none can proceed
                    // The priority car will still be checked for yielding cars in is_priority_path_clear
                    if selected_car_id.is_none() && !conflicting_cars_in_intersection.is_empty() {
                        // Select the highest priority car (first in sorted list)
                        selected_car_id = Some(conflicting_cars_in_intersection[0].0);
                        println!("PRIORITY FALLBACK: No clear path found, forcing selection of highest priority car {}", selected_car_id.unwrap());
                    }
                }
                
                // Set the selected car as active
                self.active_priority_car = selected_car_id;
                
                if let Some(active_id) = self.active_priority_car {
                    println!("PRIORITY RESOLUTION: Car {} (priority {}) selected to proceed", 
                        active_id, 
                        self.cars.iter().find(|c| c.id == active_id).map(|c| c.priority).unwrap_or(0));
                    
                    // Check if the priority car's path is clear and apply 30% speed boost
                    self.apply_priority_speed_boost(active_id);
                }
            }
            
            // Set yielding status: only active car proceeds, all others yield
            // BUT: Don't set cars to yielding if they were just cleared by priority clearance
            // (This prevents cleared cars from being immediately re-set to yielding)
            // First pass: Check path clear status for priority car
            let priority_path_clear = if let Some(priority_id) = self.active_priority_car {
                self.is_priority_path_clear(priority_id)
            } else {
                false
            };
            
            // Second pass: Apply yielding status and speed boost
            for (car_id, _priority) in &conflicting_cars_in_intersection {
                if let Some(car) = self.cars.iter_mut().find(|c| c.id == *car_id) {
                    if Some(*car_id) == self.active_priority_car {
                        // Active car: proceed (not yielding)
                        car.is_yielding = false;
                        car.warning_state = WarningState::None;
                        car.conflict_distance = f32::INFINITY; // CRITICAL: Clear conflict distance when becoming priority
                        
                        // Apply priority speed boost if path is clear
                        if priority_path_clear {
                            if !car.has_priority_boost {
                                car.has_priority_boost = true;
                                car.speed_controller.v_max = 130.0; // 30% boost (100 * 1.3)
                                car.speed_controller.v_target = 130.0;
                                println!("PRIORITY BOOST: Car {} granted 30% speed boost (v_max: 130.0, path clear)", car_id);
                            }
                        } else {
                            // Path not clear - remove boost if active
                            if car.has_priority_boost {
                                car.has_priority_boost = false;
                                car.speed_controller.v_max = 100.0;
                                car.speed_controller.v_target = car.speed_controller.v_target.min(100.0);
                                println!("PRIORITY BOOST REMOVED: Car {} lost boost (path blocked)", car_id);
                            }
                        }
                        
                    } else {
                        // Other cars: must yield
                        // CRITICAL FIX: If a car is in conflicting_cars_in_intersection, it's actively in conflict
                        // and MUST hard stop, regardless of whether it was previously cleared
                        // The gentle yield should only apply to cars that are NOT in the conflict list
                        // (i.e., they were cleared and are no longer in conflict)
                        let _car_speed = car.speed_controller.get_speed();
                        let _is_moving = _car_speed > 5.0;
                        
                        // Since this car is in conflicting_cars_in_intersection, it's in conflict - MUST hard stop
                        car.is_yielding = true;
                        car.warning_state = WarningState::Red; // Hard stop
                        // if _is_moving {
                        //     println!("DEBUG: Car {} set to YIELD (HARD STOP, in conflict with priority car, speed: {:.1})", car_id, car_speed);
                        // } else {
                        //     println!("DEBUG: Car {} set to YIELD (waiting for priority car)", car_id);
                        // }
                    }
                }
            }
            
            // CRITICAL: Return early to prevent old conflict resolution from overriding
            return;
        }
        
        // If no conflicting cars in intersection, use old method for cars approaching
        if conflicting_cars_in_intersection.is_empty() {
            // Process each conflict for approaching cars
            for (car1_id, car2_id) in conflicts {
            if let (Some(car1), Some(car2)) = (
                self.cars.iter().find(|c| c.id == car1_id),
                self.cars.iter().find(|c| c.id == car2_id)
            ) {
                // Calculate conflict point between the two paths
                let conflict_point = self.radar_system.calculate_conflict_point(car1, car2);
                
                // Create detected cars for priority calculation
                // Calculate dynamic arrival time based on current speed and distance
                let arrival_time1 = self.calculate_arrival_time(car1);
                let arrival_time2 = self.calculate_arrival_time(car2);
                
                let detected_car1 = DetectedCar {
                    car_id: car1.id,
                    position: car1.pos,
                    velocity: self.radar_system.calculate_velocity(car1),
                    direction: self.radar_system.get_car_direction(car1),
                    entry_time: arrival_time1,
                    path_type: self.radar_system.determine_path_type(car1),
                };
                
                let detected_car2 = DetectedCar {
                    car_id: car2.id,
                    position: car2.pos,
                    velocity: self.radar_system.calculate_velocity(car2),
                    direction: self.radar_system.get_car_direction(car2),
                    entry_time: arrival_time2,
                    path_type: self.radar_system.determine_path_type(car2),
                };
                
                let (priority1, priority2) = self.radar_system.calculate_priority(&detected_car1, &detected_car2);
                
                // Safety margin: lower priority cars should stop this distance before conflict point
                let safety_margin = 80.0; // Stop 80px before conflict point
                
                // Set yielding status and warning states based on priority and distance to conflict point
                if let Some(car1) = self.cars.iter_mut().find(|c| c.id == car1_id) {
                    if priority1 == Priority::Low {
                        car1.is_yielding = true;
                        
                        // Calculate distance to conflict point (with safety margin)
                        let distance_to_conflict = if let Some(conflict_pt) = conflict_point {
                            let dist = self.radar_system.calculate_distance_to_conflict_point(car1, conflict_pt);
                            // Subtract safety margin so car stops before conflict point
                            (dist - safety_margin).max(0.0)
                        } else {
                            // Fallback: use distance to intersection boundary
                            self.radar_system.calculate_distance_to_conflict(car1.pos)
                        };
                        
                        car1.conflict_distance = distance_to_conflict;
                        
                        // Outside intersection: only gentle pre-brake (Green). Inside: allow strong slow (Red).
                        let inside = self.radar_system.is_in_intersection(car1.pos);
                        if inside {
                            if distance_to_conflict <= 100.0 {
                                car1.warning_state = WarningState::Red;
                            } else if distance_to_conflict <= 200.0 {
                                car1.warning_state = WarningState::Green;
                            }
                        } else {
                            if distance_to_conflict <= 200.0 {
                                car1.warning_state = WarningState::Green;
                            }
                        }
                        
                        //     car1.id, distance_to_conflict, safety_margin, car1.warning_state);
                    } else {
                        // High-priority car: outside intersection may gently slow if extremely close,
                        // but inside intersection it should proceed at normal speed.
                        let inside = self.radar_system.is_in_intersection(car1.pos);
                        if !inside {
                            let distance = self.radar_system.calculate_distance_to_conflict(car1.pos);
                            if distance <= 100.0 {
                                car1.warning_state = WarningState::Green;
                            }
                        } else {
                            car1.warning_state = WarningState::None;
                        }
                    }
                }
                
                if let Some(car2) = self.cars.iter_mut().find(|c| c.id == car2_id) {
                    if priority2 == Priority::Low {
                        car2.is_yielding = true;
                        
                        // Calculate distance to conflict point (with safety margin)
                        let distance_to_conflict = if let Some(conflict_pt) = conflict_point {
                            let dist = self.radar_system.calculate_distance_to_conflict_point(car2, conflict_pt);
                            // Subtract safety margin so car stops before conflict point
                            (dist - safety_margin).max(0.0)
                        } else {
                            // Fallback: use distance to intersection boundary
                            self.radar_system.calculate_distance_to_conflict(car2.pos)
                        };
                        
                        car2.conflict_distance = distance_to_conflict;
                        
                        // Outside intersection: only gentle pre-brake (Green). Inside: allow strong slow (Red).
                        let inside = self.radar_system.is_in_intersection(car2.pos);
                        if inside {
                            if distance_to_conflict <= 100.0 {
                                car2.warning_state = WarningState::Red;
                            } else if distance_to_conflict <= 200.0 {
                                car2.warning_state = WarningState::Green;
                            }
                        } else {
                            if distance_to_conflict <= 200.0 {
                                car2.warning_state = WarningState::Green;
                            }
                        }
                        
                        //     car2.id, distance_to_conflict, safety_margin, car2.warning_state);
                    } else {
                        // High-priority car: outside intersection may gently slow if extremely close,
                        // but inside intersection it should proceed at normal speed.
                        let inside = self.radar_system.is_in_intersection(car2.pos);
                        if !inside {
                            let distance = self.radar_system.calculate_distance_to_conflict(car2.pos);
                            if distance <= 100.0 {
                                car2.warning_state = WarningState::Green;
                            }
                        } else {
                            car2.warning_state = WarningState::None;
                        }
                    }
                }
            }
            }
        }
    }
    
    // Check if a car has a clear path to exit the intersection
    fn has_clear_path_to_exit(&self, car_id: u32, conflicting_cars: &[(u32, u32)]) -> bool {
        if let Some(car) = self.cars.iter().find(|c| c.id == car_id && c.active) {
            // Simple check: car is not blocked by other conflicting cars that are ahead
            // For now, assume all cars have a clear path if they're not stopped
            // (This is a simplified check - can be enhanced later)
            let car_speed = car.speed_controller.get_speed();
            
            // If car is moving, it likely has a path
            if car_speed > 1.0 {
                return true;
            }
            
            // If car is stopped, check if it's blocked by other conflicting cars
            for (other_id, _) in conflicting_cars {
                if *other_id == car_id {
                    continue;
                }
                if let Some(other_car) = self.cars.iter().find(|c| c.id == *other_id && c.active) {
                    // Check if other car is ahead and blocking
                    let dx = other_car.pos.0 - car.pos.0;
                    let dy = other_car.pos.1 - car.pos.1;
                    let distance = (dx * dx + dy * dy).sqrt();
                    
                    // If other car is very close and ahead, might be blocking
                    if distance < 50.0 {
                        // Check direction
                        if let Some(target) = car.path.get_current_target() {
                            let car_dx = target.x - car.pos.0;
                            let car_dy = target.y - car.pos.1;
                            let car_dist = (car_dx * car_dx + car_dy * car_dy).sqrt();
                            if car_dist > 0.1 {
                                let car_dir = (car_dx / car_dist, car_dy / car_dist);
                                let to_other = (dx / distance, dy / distance);
                                let dot = car_dir.0 * to_other.0 + car_dir.1 * to_other.1;
                                // If other car is ahead (dot > 0.5) and very close, it might be blocking
                                if dot > 0.5 {
                                    return false;
                                }
                            }
                        }
                    }
                }
            }
            
            // Default: assume clear path
            return true;
        }
        false
    }
    
    pub fn toggle_hitboxes(&mut self) {
        self.show_hitboxes = !self.show_hitboxes;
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
    
    // Get crossing time statistics
    pub fn get_crossing_time_stats(&self) -> (f32, f32) {
        let min_time = if self.min_crossing_time == f32::INFINITY {
            0.0
        } else {
            self.min_crossing_time
        };
        (min_time, self.max_crossing_time)
    }
    
    // Check if car is approaching intersection (within a certain distance threshold)
    fn is_approaching_intersection(&self, car: &Car) -> bool {
        // Define intersection boundaries - MUST match RadarSystem and Car bounds!
        let intersection_min_x = 325.0;
        let intersection_max_x = 675.0;
        let intersection_min_y = 360.0;
        let intersection_max_y = 700.0;
        
        let (x, y) = car.pos;
        
        // Only consider cars very close to intersection boundary (stop closer)
        let approaching_threshold = 80.0; // Reduced from 150 to 80 - cars stop much closer
        
        // Only consider cars that are outside the intersection
        if x >= intersection_min_x && x <= intersection_max_x && y >= intersection_min_y && y <= intersection_max_y {
            return false; // Already inside
        }
        
        // Check if car will enter intersection based on its next target
        if let Some(target) = car.path.get_current_target() {
            let dx = target.x - x;
            let dy = target.y - y;
            let distance_to_target = (dx * dx + dy * dy).sqrt();
            
            if distance_to_target > 0.0 {
                // Calculate distance to nearest intersection edge
                let dist_to_x_min = (x - intersection_min_x).abs();
                let dist_to_x_max = (x - intersection_max_x).abs();
                let dist_to_y_min = (y - intersection_min_y).abs();
                let dist_to_y_max = (y - intersection_max_y).abs();
                
                let min_dist_to_edge = dist_to_x_min.min(dist_to_x_max).min(dist_to_y_min).min(dist_to_y_max);
                
                // Check if the car's movement direction will take it into the intersection
                let direction_x = dx / distance_to_target;
                let direction_y = dy / distance_to_target;
                
                // Determine which edge the car is approaching
                let approaching_edge = if dist_to_x_min < dist_to_x_max.min(dist_to_y_min).min(dist_to_y_max) {
                    // Approaching from left (x_min edge)
                    direction_x > 0.0 // Moving right
                } else if dist_to_x_max < dist_to_y_min.min(dist_to_y_max) {
                    // Approaching from right (x_max edge)  
                    direction_x < 0.0 // Moving left
                } else if dist_to_y_min < dist_to_y_max {
                    // Approaching from top (y_min edge)
                    direction_y > 0.0 // Moving down
                } else {
                    // Approaching from bottom (y_max edge)
                    direction_y < 0.0 // Moving up
                };
                
                // Car is approaching if close to edge and moving toward intersection
                min_dist_to_edge < approaching_threshold && approaching_edge
            } else {
                false
            }
        } else {
            false
        }
    }
    
    // Apply safe spacing: Stop only if intersection blocked OR stopped car ahead in same lane
    fn apply_safe_spacing(&mut self, car_index: usize, dt: f32, cars_in_intersection_count: usize) {
        use crate::types::CAR_HEIGHT;
        
        let minimum_center_distance = CAR_HEIGHT + 20.0; // 70px minimum (20px gap between cars)
        let safe_following_distance = minimum_center_distance + 30.0; // 100px - stop before reaching minimum
        
        let car = &self.cars[car_index];
        
        // Don't apply spacing if car has already passed through intersection
        if car.has_passed_intersection {
            return;
        }
        
        // RULE 1: Check if car is yielding
        // CRITICAL: Stop yielding cars BEFORE they reach the conflict point or if already in intersection
        if car.is_yielding {
            // Case 1: Car is approaching intersection and has conflict_distance set
            if car.conflict_distance < f32::INFINITY && car.conflict_distance > 0.0 {
                // conflict_distance is the distance to conflict point (with safety margin already subtracted)
                // We need to check if car is within that distance. Since conflict point is inside intersection,
                // we approximate by checking if car is close to intersection boundary and within conflict_distance
                let distance_to_intersection = self.radar_system.calculate_distance_to_conflict(car.pos);
                
                // Stop if we're within conflict_distance of where we should stop
                // Add small threshold to account for movement this frame
                let stop_threshold = 30.0;
                if distance_to_intersection <= car.conflict_distance + stop_threshold {
                    let car = &mut self.cars[car_index];
                    // if car.speed_controller.v_target > 0.0 {
                    //     println!("CONFLICT POINT STOP: Car {} stopping before conflict point (distance to intersection: {:.1}px, conflict_distance: {:.1}px)", 
                    //         car.id, distance_to_intersection, car.conflict_distance);
                    // }
                    car.speed_controller.v_target = 0.0;
                    car.speed_controller.update(dt);
                    return;
                }
            }
            
            // Case 2: Car is approaching intersection and will yield (no conflict_distance set yet)
            // Stop before entering to avoid reaching conflict point
            let is_approaching = self.is_approaching_intersection(car);
            if is_approaching && !car.is_in_intersection() {
                let distance_to_intersection = self.radar_system.calculate_distance_to_conflict(car.pos);
                // Stop when close to intersection boundary (safety margin)
                let stop_distance = 50.0; // Stop 50px before intersection
                if distance_to_intersection <= stop_distance {
                    let car = &mut self.cars[car_index];
                    // if car.speed_controller.v_target > 0.0 {
                    //     println!("YIELDING STOP (APPROACHING): Car {} stopping before intersection (distance: {:.1}px, yielding to priority car)", 
                    //         car.id, distance_to_intersection);
                    // }
                    car.speed_controller.v_target = 0.0;
                    car.speed_controller.update(dt);
                    return;
                }
            }
            
            // Case 3: Car is already inside intersection and yielding (conflict_distance not set)
            // Stop immediately to avoid reaching conflict point
            if car.is_in_intersection() {
                let car = &mut self.cars[car_index];
                // if car.speed_controller.v_target > 0.0 {
                //     println!("YIELDING STOP: Car {} stopping inside intersection (yielding to priority car)", car.id);
                // }
                car.speed_controller.v_target = 0.0;
                car.speed_controller.update(dt);
                return;
            }
        }
        
        // RULE 2: Check if intersection is full OR not car's turn to enter
        // If so, stop at intersection boundary (when approaching)
        let is_approaching = self.is_approaching_intersection(car);
        let intersection_full = cars_in_intersection_count >= self.intersection_capacity;
        let is_yielding = car.is_yielding; // Car is yielding = not its turn
        
        if is_approaching && (intersection_full || is_yielding) {
            // Stop at intersection boundary
            let car = &mut self.cars[car_index];
            // if car.speed_controller.v_target > 0.0 {
            //     println!("INTERSECTION STOP: Car {} stopping at intersection (full: {}, yielding: {})", 
            //         car.id, intersection_full, is_yielding);
            // }
            car.speed_controller.v_target = 0.0;
            car.speed_controller.update(dt);
            return;
        }
        
        // RULE 2: Check for STOPPED car ahead in same lane
        // Only stop if car ahead is actually stopped (speed < 1.0), not just moving slowly
        let mut min_distance_to_stopped_car = f32::INFINITY;
        let mut stopped_car_ahead = false;
        
        for other_car in &self.cars {
            if !other_car.active || other_car.id == car.id || other_car.has_passed_intersection {
                continue;
            }
            
            // Only check cars in the same lane
            if !self.are_cars_aligned(car, other_car) {
                continue;
            }
            
            let separation = self.calculate_car_separation(car, other_car);
            
            // Only consider cars ahead (positive separation)
            if separation > 0.0 && separation < min_distance_to_stopped_car {
                // Check if this car ahead is STOPPED (not just moving slowly)
                let other_car_speed = other_car.speed_controller.get_speed();
                if other_car_speed < 1.0 {
                    // Car ahead is stopped!
                    stopped_car_ahead = true;
                    min_distance_to_stopped_car = separation;
                }
            }
        }
        
        // Apply spacing logic
        let car = &mut self.cars[car_index];
        
        if stopped_car_ahead && min_distance_to_stopped_car <= safe_following_distance {
            // STOPPED car ahead in same lane - stop at safe distance
            // if car.speed_controller.v_target > 0.0 {
            //     println!("SPACING STOP: Car {} stopping for stopped car ahead (distance: {:.1}px, safe: {:.1}px)", 
            //         car.id, min_distance_to_stopped_car, safe_following_distance);
            // }
            car.speed_controller.v_target = 0.0;
            car.speed_controller.update(dt);
            
        } else {
            // No stopped car ahead - continue at normal speed
            // Don't stop for moving cars - they'll clear the intersection
            car.speed_controller.v_target = car.speed_controller.v_max;
            car.speed_controller.update(dt);
        }
    }
    
    // Check if two cars are in the same lane (same path AND same direction AND laterally close)
    fn are_cars_aligned(&self, car1: &Car, car2: &Car) -> bool {
        // CRITICAL FIX: First check if cars are on the same path (same lane)
        // Compare waypoints to determine if they're on the same path
        let waypoints1 = car1.path.waypoints();
        let waypoints2 = car2.path.waypoints();
        
        // If different number of waypoints, definitely different paths
        if waypoints1.len() != waypoints2.len() {
            return false;
        }
        
        // Check if all waypoints match (with small tolerance for floating point)
        let waypoint_tolerance = 1.0; // 1px tolerance
        for (w1, w2) in waypoints1.iter().zip(waypoints2.iter()) {
            let dx = (w1.x - w2.x).abs();
            let dy = (w1.y - w2.y).abs();
            if dx > waypoint_tolerance || dy > waypoint_tolerance {
                // Different paths - not in same lane
                return false;
            }
        }
        
        // Cars are on the same path - now check direction and lateral alignment
        if let (Some(target1), Some(target2)) = (car1.path.get_current_target(), car2.path.get_current_target()) {
            let dx1 = target1.x - car1.pos.0;
            let dy1 = target1.y - car1.pos.1;
            let dist1 = (dx1 * dx1 + dy1 * dy1).sqrt();
            
            let dx2 = target2.x - car2.pos.0;
            let dy2 = target2.y - car2.pos.1;
            let dist2 = (dx2 * dx2 + dy2 * dy2).sqrt();
            
            if dist1 > 0.1 && dist2 > 0.1 {
                // Check 1: Are they moving in the same direction?
                let dir1 = (dx1 / dist1, dy1 / dist1);
                let dir2 = (dx2 / dist2, dy2 / dist2);
                let dot_product = dir1.0 * dir2.0 + dir1.1 * dir2.1;
                
                // Must be moving in same direction (within ~45 degrees)
                if dot_product <= 0.7 {
                    return false;  // Different directions
                }
                
                // Check 2: Are they laterally close (same lane)?
                // Calculate perpendicular distance between the two cars
                let dx_between = car2.pos.0 - car1.pos.0;
                let dy_between = car2.pos.1 - car1.pos.1;
                
                // Calculate lateral offset (perpendicular to car1's direction)
                // This is the cross product magnitude divided by direction length (which is 1)
                let lateral_offset = (dir1.0 * dy_between - dir1.1 * dx_between).abs();
                
                // Cars are in same lane if laterally within 80px (accounts for lane width ~50-100px)
                return lateral_offset < 80.0;
            }
        }
        // If we can't determine direction, assume they're NOT aligned (be conservative)
        false
    }
    
    // Calculate separation between two cars (returns actual distance)
    fn calculate_car_separation(&self, car1: &Car, car2: &Car) -> f32 {
        // Simple Euclidean distance calculation
        let dx = car2.pos.0 - car1.pos.0;
        let dy = car2.pos.1 - car1.pos.1;
        let distance = (dx * dx + dy * dy).sqrt();
        
        // Determine if car2 is ahead or behind car1 based on their movement direction
        if let Some(target1) = car1.path.get_current_target() {
            let dx1 = target1.x - car1.pos.0;
            let dy1 = target1.y - car1.pos.1;
            let dist1 = (dx1 * dx1 + dy1 * dy1).sqrt();
            
            if dist1 > 0.0 {
                let direction1 = (dx1 / dist1, dy1 / dist1);
                let to_car2 = (dx / distance, dy / distance);
                let dot_product = direction1.0 * to_car2.0 + direction1.1 * to_car2.1;
                
                // Positive dot product means car2 is ahead of car1, negative means behind
                // Return signed distance: positive if ahead, negative if behind
                distance * dot_product
            } else {
                // Car1 has no target, use simple distance
                distance
            }
        } else {
            // Car1 has no target, use simple distance
            distance
        }
    }
    
    // Calculate estimated arrival time at intersection based on current speed and distance
    fn calculate_arrival_time(&self, car: &Car) -> f32 {
        // If car is already in intersection, use current entry time
        if car.intersection_entry_time > 0.0 {
            return car.intersection_entry_time;
        }
        
        // Calculate distance to intersection
        let distance_to_intersection = self.radar_system.calculate_distance_to_conflict(car.pos);
        
        // Get current speed
        let current_speed = car.speed_controller.get_speed();
        
        // Calculate time to reach intersection (distance / speed)
        let time_to_arrive = if current_speed > 0.1 {
            distance_to_intersection / current_speed
        } else {
            f32::INFINITY // Car is stopped, won't arrive
        };
        
        // Convert to a comparable arrival time value
        // Smaller values mean arriving sooner
        time_to_arrive
    }
    
    // Check if the priority car's path is clear (no slow/stopped cars ahead)
    fn is_priority_path_clear(&self, priority_car_id: u32) -> bool {
        let priority_car = match self.cars.iter().find(|c| c.id == priority_car_id) {
            Some(car) => car,
            None => return false,
        };
        
        // Check if priority car has emergency override (more lenient path check)
        let has_override = priority_car.emergency_override_active;
        
        // Get priority car's direction first (needed for path checks)
        let priority_dir = if let Some(target) = priority_car.path.get_current_target() {
            let dx = target.x - priority_car.pos.0;
            let dy = target.y - priority_car.pos.1;
            let dist = (dx * dx + dy * dy).sqrt();
            if dist > 0.1 {
                (dx / dist, dy / dist)
            } else {
                return true; // At target, path is clear
            }
        } else {
            return true; // No target, path is clear
        };
        
        // CRITICAL FIX: Check if there are yielding cars in the intersection that are actually
        // in the priority car's path (not just nearby on crossing paths)
        // This prevents priority car from moving when yielding cars are in collision path
        for other_car in &self.cars {
            if other_car.id == priority_car_id || !other_car.active {
                continue;
            }
            
            // Only check cars that are in intersection and yielding
            if !other_car.is_in_intersection() || !other_car.is_yielding {
                continue;
            }
            
            // Calculate distance to yielding car
            let dx = other_car.pos.0 - priority_car.pos.0;
            let dy = other_car.pos.1 - priority_car.pos.1;
            let distance = (dx * dx + dy * dy).sqrt();
            
            // Only block if yielding car is very close (within 40px) AND in the path
            // This prevents blocking priority car when yielding car is on a crossing path that won't collide
            if distance < 40.0 {
                // Check if yielding car is in the priority car's forward path
                let to_yielding = (dx / distance, dy / distance);
                let dot = priority_dir.0 * to_yielding.0 + priority_dir.1 * to_yielding.1;
                
                // If yielding car is ahead (dot > 0.3 means within ~72 degrees), it's in the path
                if dot > 0.3 {
                    return false; // Yielding car in path - path not clear
                }
            }
        }
        
        // Check all other cars to see if any are blocking the path
        for other_car in &self.cars {
            if other_car.id == priority_car_id || !other_car.active {
                continue;
            }
            
            // Calculate distance and direction to other car
            let dx = other_car.pos.0 - priority_car.pos.0;
            let dy = other_car.pos.1 - priority_car.pos.1;
            let distance = (dx * dx + dy * dy).sqrt();
            
            if distance < 0.1 {
                continue; // Same position
            }
            
            // Check if other car is ahead in the priority car's path
            let to_other = (dx / distance, dy / distance);
            let dot = priority_dir.0 * to_other.0 + priority_dir.1 * to_other.1;
            
            // CRITICAL FIX: Use stricter angle check if car has emergency override
            // With override: only block if car is DIRECTLY in front (dot > 0.8, ~36 degrees)
            // Without override: normal check (dot > 0.5, ~60 degrees)
            // This allows cars with override to proceed straight even if cars are on the side
            let angle_threshold = if has_override { 0.8 } else { 0.5 };
            let distance_threshold = if has_override { 80.0 } else { 150.0 };
            
            // If other car is ahead and close
            if dot > angle_threshold && distance < distance_threshold {
                // CRITICAL FIX: Don't block priority car if the other car is yielding
                // Yielding cars are stopped/slow because they're yielding TO the priority car
                // They should not block the priority car's path
                if other_car.is_yielding {
                    continue; // Skip yielding cars - they won't block priority car
                }
                
                // Check if other car is slow or stopped (only for non-yielding cars)
                let other_speed = other_car.speed_controller.get_speed();
                if other_speed < 50.0 { // Car moving slower than 50% of normal speed
                    if has_override {
                        println!("PATH CHECK: Car {} with override blocked by Car {} (dot: {:.2}, dist: {:.1}px, speed: {:.1})", 
                            priority_car_id, other_car.id, dot, distance, other_speed);
                    }
                    return false; // Path is blocked by slow/stopped car
                }
            }
        }
        
        true // Path is clear
    }
    
    // Evaluate a car for deadlock resolution priority
    // Returns a score: higher = better candidate (straight + no collision + clear path)
    fn evaluate_car_for_deadlock_resolution(&self, car_id: u32, conflicting_cars: &[(u32, u32)]) -> f32 {
        let car = match self.cars.iter().find(|c| c.id == car_id && c.active) {
            Some(c) => c,
            None => return -1.0, // Invalid car
        };
        
        let mut score = 0.0;
        
        // 1. Prefer straight paths (PathType::Straight)
        let path_type = self.radar_system.determine_path_type(car);
        if path_type == crate::types::PathType::Straight {
            score += 100.0; // Big bonus for going straight
        }
        
        // 2. Check if path is clear (won't hit cars)
        if self.is_priority_path_clear(car_id) {
            score += 50.0; // Bonus for clear path
        } else {
            return -1.0; // Must have clear path
        }
        
        // 3. Check if car won't collide with other conflicting cars
        let mut will_collide = false;
        for (other_id, _) in conflicting_cars {
            if *other_id == car_id {
                continue;
            }
            if let Some(other_car) = self.cars.iter().find(|c| c.id == *other_id && c.active) {
                // Simple collision check: if cars are very close and moving towards each other
                let dx = other_car.pos.0 - car.pos.0;
                let dy = other_car.pos.1 - car.pos.1;
                let distance = (dx * dx + dy * dy).sqrt();
                
                if distance < 80.0 { // Within collision risk distance
                    // Check if they're moving towards each other
                    let car_dir = if let Some(target) = car.path.get_current_target() {
                        let dx_car = target.x - car.pos.0;
                        let dy_car = target.y - car.pos.1;
                        let dist_car = (dx_car * dx_car + dy_car * dy_car).sqrt();
                        if dist_car > 0.1 {
                            (dx_car / dist_car, dy_car / dist_car)
                        } else {
                            (0.0, 0.0)
                        }
                    } else {
                        (0.0, 0.0)
                    };
                    
                    let to_other = if distance > 0.1 {
                        (dx / distance, dy / distance)
                    } else {
                        (0.0, 0.0)
                    };
                    
                    let dot = car_dir.0 * to_other.0 + car_dir.1 * to_other.1;
                    if dot > 0.3 { // Moving towards each other
                        will_collide = true;
                        break;
                    }
                }
            }
        }
        
        if will_collide {
            return -1.0; // Will collide, not a good candidate
        }
        
        // 4. Prefer cars that are already moving (not completely stopped)
        let speed = car.speed_controller.get_speed();
        score += speed * 0.5; // Small bonus for speed
        
        score
    }
    
    // Apply priority speed boost to the active priority car
    fn apply_priority_speed_boost(&mut self, priority_car_id: u32) {
        // First check if car is in intersection (without mutable borrow)
        let is_in_intersection = self.cars.iter()
            .find(|c| c.id == priority_car_id)
            .map(|c| c.is_in_intersection())
            .unwrap_or(false);
        
        if !is_in_intersection {
            return;
        }
        
        // Check if path is clear
        let path_clear = self.is_priority_path_clear(priority_car_id);
        
        // Now apply boost with mutable borrow
        if let Some(car) = self.cars.iter_mut().find(|c| c.id == priority_car_id) {
            let had_boost_before = car.has_priority_boost;
            
            if path_clear {
                if !car.has_priority_boost {
                    car.has_priority_boost = true;
                    car.speed_controller.v_max = 130.0; // 30% boost (100 * 1.3)
                    car.speed_controller.v_target = 130.0;
                    println!("PRIORITY BOOST: Car {} granted 30% speed boost (v_max: 130.0, path clear)", priority_car_id);
                    
                    // Track deadlock: if same car lost boost and gained it again
                    if self.last_priority_car == Some(priority_car_id) && !had_boost_before {
                        self.priority_boost_flip_count += 1;
                    } else {
                        self.priority_boost_flip_count = 0; // Reset if different car
                    }
                }
            } else {
                // Path not clear - remove boost if active
                if car.has_priority_boost {
                    car.has_priority_boost = false;
                    car.speed_controller.v_max = 100.0;
                    car.speed_controller.v_target = car.speed_controller.v_target.min(100.0);
                    println!("PRIORITY BOOST REMOVED: Car {} lost boost (path blocked)", priority_car_id);
                    
                    // Track deadlock: if same car gained boost and lost it again
                    if self.last_priority_car == Some(priority_car_id) && had_boost_before {
                        self.priority_boost_flip_count += 1;
                    } else {
                        self.priority_boost_flip_count = 0; // Reset if different car
                    }
                }
            }
            
            // Update last priority car
            self.last_priority_car = Some(priority_car_id);
            
            // Detect deadlock: if same car has flipped boost 3+ times
            if self.priority_boost_flip_count >= 3 {
                self.deadlock_detected = true;
                println!("DEADLOCK DETECTED: Car {} has flipped boost {} times", priority_car_id, self.priority_boost_flip_count);
            } else if self.priority_boost_flip_count == 0 {
                // Reset deadlock flag when no flips
                self.deadlock_detected = false;
            }
        }
    }
    
    // Detect and resolve emergency conflicts (both cars stopped/braking)
    // Returns true if emergency was resolved
    fn detect_and_resolve_emergency_conflicts(&mut self) -> bool {
        let mut emergency_pairs: Vec<(u32, u32)> = Vec::new();
        
        // Find pairs of cars in intersection that are both stopped/emergency braking
        for i in 0..self.cars.len() {
            if !self.cars[i].active || !self.cars[i].is_in_intersection() {
                continue;
            }
            
            let car1_stopped = self.cars[i].speed_controller.get_speed() < 5.0 || self.cars[i].emergency_brake_active;
            if !car1_stopped {
                continue;
            }
            
            for j in (i + 1)..self.cars.len() {
                if !self.cars[j].active || !self.cars[j].is_in_intersection() {
                    continue;
                }
                
                let car2_stopped = self.cars[j].speed_controller.get_speed() < 5.0 || self.cars[j].emergency_brake_active;
                if !car2_stopped {
                    continue;
                }
                
                // Check if they're close enough to be in conflict
                let dx = self.cars[j].pos.0 - self.cars[i].pos.0;
                let dy = self.cars[j].pos.1 - self.cars[i].pos.1;
                let distance = (dx * dx + dy * dy).sqrt();
                
                if distance < 100.0 {
                    // Emergency conflict detected
                    emergency_pairs.push((self.cars[i].id, self.cars[j].id));
                    println!("EMERGENCY CONFLICT: Car {} and Car {} both stopped in intersection (dist: {:.1}px)", 
                        self.cars[i].id, self.cars[j].id, distance);
                }
            }
        }
        
        if emergency_pairs.is_empty() {
            return false;
        }
        
        // Resolve each emergency pair
        for (car1_id, car2_id) in emergency_pairs {
            // Evaluate which car has clear path
            let car1_score = self.evaluate_car_for_emergency_resolution(car1_id);
            let car2_score = self.evaluate_car_for_emergency_resolution(car2_id);
            
            let selected_car_id = if car1_score > car2_score {
                car1_id
            } else {
                car2_id
            };
            
            println!("EMERGENCY RESOLUTION: Car {} selected to proceed (score: {:.1} vs {:.1})", 
                selected_car_id, car1_score.max(car2_score), car1_score.min(car2_score));
            
            // Force selected car to become priority
            self.active_priority_car = Some(selected_car_id);
            
            // Clear emergency brake and reset speeds
            if let Some(car) = self.cars.iter_mut().find(|c| c.id == selected_car_id) {
                car.emergency_brake_active = false;
                car.is_yielding = false;
                car.speed_controller.v_target = 100.0;
                car.speed_controller.v_max = 130.0; // Give it priority boost
                car.has_priority_boost = true;
                // CRITICAL: Activate emergency override to prevent re-triggering
                car.emergency_override_active = true;
                car.emergency_override_timer = 2.0; // Override for 2 seconds
                println!("EMERGENCY RESOLUTION: Car {} resuming with priority boost (override active for 2s)", selected_car_id);
            }
            
            // Force other car to yield
            let other_car_id = if selected_car_id == car1_id { car2_id } else { car1_id };
            if let Some(car) = self.cars.iter_mut().find(|c| c.id == other_car_id) {
                car.is_yielding = true;
                car.speed_controller.v_target = 0.0;
                println!("EMERGENCY RESOLUTION: Car {} forced to yield", other_car_id);
            }
        }
        
        true
    }
    
    // Evaluate car for emergency resolution (higher score = better candidate)
    fn evaluate_car_for_emergency_resolution(&self, car_id: u32) -> f32 {
        let car = match self.cars.iter().find(|c| c.id == car_id && c.active) {
            Some(c) => c,
            None => return -1.0,
        };
        
        let mut score = 0.0;
        
        // 1. Prefer cars with clear path
        if self.is_priority_path_clear(car_id) {
            score += 100.0;
        } else {
            return -1.0; // Must have clear path
        }
        
        // 2. Prefer straight paths
        let path_type = self.radar_system.determine_path_type(car);
        if path_type == crate::types::PathType::Straight {
            score += 50.0;
        }
        
        // 3. Prefer cars closer to exit
        let distance_to_exit = self.radar_system.calculate_distance_to_conflict(car.pos);
        score += (200.0 - distance_to_exit).max(0.0) * 0.5; // Closer to exit = higher score
        
        // 4. Consider priority (lower priority number = higher score)
        score += (1000.0 - car.priority as f32) * 0.1;
        
        score
    }
    
    // Check if approaching car can safely enter intersection
    // Returns true if car should wait (entry would cause unsolvable conflict)
    fn should_block_entry(&self, car_id: u32) -> bool {
        let car = match self.cars.iter().find(|c| c.id == car_id && c.active) {
            Some(c) => c,
            None => return false,
        };
        
        // Only check for cars approaching (not inside yet)
        if car.is_in_intersection() {
            return false;
        }
        
        // Check if car is near intersection (within 100px)
        let distance_to_intersection = self.radar_system.calculate_distance_to_conflict(car.pos);
        if distance_to_intersection > 100.0 {
            return false; // Too far away, don't block
        }
        
        // Simulate entry: predict if entering would cause unsolvable conflict
        // Get car's direction and speed
        let car_speed = car.speed_controller.get_speed();
        let car_dir = if let Some(target) = car.path.get_current_target() {
            let dx = target.x - car.pos.0;
            let dy = target.y - car.pos.1;
            let dist = (dx * dx + dy * dy).sqrt();
            if dist > 0.1 {
                (dx / dist, dy / dist)
            } else {
                return false;
            }
        } else {
            return false;
        };
        
        // Project car's position when it enters intersection (0.5 seconds ahead)
        let entry_time = distance_to_intersection / car_speed.max(1.0);
        let entry_pos = (
            car.pos.0 + car_dir.0 * car_speed * entry_time,
            car.pos.1 + car_dir.1 * car_speed * entry_time
        );
        
        // Check for conflicts with cars already inside intersection
        for other_car in &self.cars {
            if other_car.id == car_id || !other_car.active {
                continue;
            }
            
            // Only check cars inside intersection
            if !other_car.is_in_intersection() {
                continue;
            }
            
            // Predict other car's position at entry time
            let other_speed = other_car.speed_controller.get_speed();
            let other_dir = if let Some(target) = other_car.path.get_current_target() {
                let dx = target.x - other_car.pos.0;
                let dy = target.y - other_car.pos.1;
                let dist = (dx * dx + dy * dy).sqrt();
                if dist > 0.1 {
                    (dx / dist, dy / dist)
                } else {
                    (0.0, 0.0)
                }
            } else {
                (0.0, 0.0)
            };
            
            let other_predicted_pos = (
                other_car.pos.0 + other_dir.0 * other_speed * entry_time,
                other_car.pos.1 + other_dir.1 * other_speed * entry_time
            );
            
            // Calculate distance at entry
            let dx = other_predicted_pos.0 - entry_pos.0;
            let dy = other_predicted_pos.1 - entry_pos.1;
            let distance_at_entry = (dx * dx + dy * dy).sqrt();
            
            // Check if would be too close (would cause unsolvable conflict)
            if distance_at_entry < 60.0 {
                // Check priorities - if other car has higher priority AND is stopped/slow, block entry
                if other_car.priority < car.priority && other_speed < 30.0 {
                    println!("ENTRY BLOCKED: Car {} waiting - would conflict with stopped higher-priority Car {} (dist: {:.1}px)", 
                        car_id, other_car.id, distance_at_entry);
                    return true;
                }
                
                // Check if other car is stopped and we can't avoid it
                if other_speed < 1.0 {
                    println!("ENTRY BLOCKED: Car {} waiting - Car {} is stopped in intersection (dist: {:.1}px)", 
                        car_id, other_car.id, distance_at_entry);
                    return true;
                }
            }
        }
        
        false // Entry is safe
    }
    
    // Predict conflicts for a car inside intersection within prediction_time seconds
    // Returns: Vec<(other_car_id, time_to_conflict, conflict_distance)>
    fn predict_conflicts_for_car(&self, car_id: u32, prediction_time: f32) -> Vec<(u32, f32, f32)> {
        let car = match self.cars.iter().find(|c| c.id == car_id && c.active) {
            Some(c) => c,
            None => return Vec::new(),
        };
        
        // Predict for cars inside intersection OR very close to entering (within 50px)
        let distance_to_intersection = self.radar_system.calculate_distance_to_conflict(car.pos);
        let is_near_entry = distance_to_intersection < 50.0 && !car.is_in_intersection();
        
        if !car.is_in_intersection() && !is_near_entry {
            return Vec::new();
        }
        
        let mut predicted_conflicts = Vec::new();
        
        // Get car's current velocity and position
        let car_speed = car.speed_controller.get_speed();
        let car_dir = if let Some(target) = car.path.get_current_target() {
            let dx = target.x - car.pos.0;
            let dy = target.y - car.pos.1;
            let dist = (dx * dx + dy * dy).sqrt();
            if dist > 0.1 {
                (dx / dist, dy / dist)
            } else {
                (0.0, 0.0)
            }
        } else {
            return Vec::new();
        };
        
        // Predict car's position after prediction_time
        let predicted_pos = (
            car.pos.0 + car_dir.0 * car_speed * prediction_time,
            car.pos.1 + car_dir.1 * car_speed * prediction_time
        );
        
        // Check against all other cars
        for other_car in &self.cars {
            if other_car.id == car_id || !other_car.active {
                continue;
            }
            
            // Only check cars inside or approaching intersection
            let other_in_intersection = other_car.is_in_intersection();
            let other_near_intersection = self.radar_system.calculate_distance_to_conflict(other_car.pos) < 200.0;
            
            if !other_in_intersection && !other_near_intersection {
                continue;
            }
            
            // Get other car's velocity and predict its position
            let other_speed = other_car.speed_controller.get_speed();
            let other_dir = if let Some(target) = other_car.path.get_current_target() {
                let dx = target.x - other_car.pos.0;
                let dy = target.y - other_car.pos.1;
                let dist = (dx * dx + dy * dy).sqrt();
                if dist > 0.1 {
                    (dx / dist, dy / dist)
                } else {
                    (0.0, 0.0)
                }
            } else {
                continue;
            };
            
            let other_predicted_pos = (
                other_car.pos.0 + other_dir.0 * other_speed * prediction_time,
                other_car.pos.1 + other_dir.1 * other_speed * prediction_time
            );
            
            // Calculate distance between predicted positions
            let dx = other_predicted_pos.0 - predicted_pos.0;
            let dy = other_predicted_pos.1 - predicted_pos.1;
            let predicted_distance = (dx * dx + dy * dy).sqrt();
            
            // If predicted distance is within collision threshold (40px for collision zone)
            if predicted_distance < 40.0 {
                // Calculate time to conflict (when they'll be closest)
                let current_distance = ((other_car.pos.0 - car.pos.0).powi(2) + (other_car.pos.1 - car.pos.1).powi(2)).sqrt();
                let relative_speed = car_speed + other_speed; // Approaching speed
                let time_to_conflict = if relative_speed > 0.1 {
                    current_distance / relative_speed
                } else {
                    prediction_time
                };
                
                // Only add if within prediction window
                if time_to_conflict <= prediction_time {
                    predicted_conflicts.push((other_car.id, time_to_conflict, predicted_distance));
                }
            }
        }
        
        // Sort by closest distance (priority to most urgent conflict)
        predicted_conflicts.sort_by(|a, b| a.2.partial_cmp(&b.2).unwrap_or(std::cmp::Ordering::Equal));
        
        predicted_conflicts
    }
    
    // Apply predictive speed adjustments for cars inside intersection
    // Returns true if any adjustments were made
    fn apply_predictive_speed_adjustments(&mut self, dt: f32) -> bool {
        let prediction_time = 3.0; // 3 seconds ahead
        let max_recursion = 3; // Limit recursive conflict resolution
        
        self.apply_predictive_speed_adjustments_recursive(dt, prediction_time, 0, max_recursion)
    }
    
    fn apply_predictive_speed_adjustments_recursive(&mut self, dt: f32, prediction_time: f32, depth: u32, max_depth: u32) -> bool {
        if depth >= max_depth {
            return false;
        }
        
        let mut adjustments_made = false;
        let mut cars_to_adjust: Vec<(u32, f32, bool)> = Vec::new(); // (car_id, target_speed, is_speedup)
        
        // First pass: identify all cars inside intersection that need adjustment
        let car_ids: Vec<u32> = self.cars.iter()
            .filter(|c| c.active && c.is_in_intersection())
            .map(|c| c.id)
            .collect();
        
        for car_id in &car_ids {
            let predicted_conflicts = self.predict_conflicts_for_car(*car_id, prediction_time);
            
            if predicted_conflicts.is_empty() {
                // No conflicts - reset to normal speed if had adjustment
                if let Some(car) = self.cars.iter().find(|c| c.id == *car_id) {
                    if car.has_predictive_adjustment {
                        cars_to_adjust.push((*car_id, 100.0, false)); // Reset to normal
                    }
                }
                continue;
            }
            
            // Get the most urgent conflict (closest distance)
            let (other_car_id, _time_to_conflict, _conflict_distance) = predicted_conflicts[0];
            
            // Determine priority between cars
            let car = self.cars.iter().find(|c| c.id == *car_id).unwrap();
            let other_car = self.cars.iter().find(|c| c.id == other_car_id).unwrap();
            
            // Use existing priority system
            let car_priority = car.priority;
            let other_priority = other_car.priority;
            
            // Higher priority (lower number) speeds up, lower priority slows down
            if car_priority < other_priority {
                // This car has higher priority - speed up
                let current_speed = car.speed_controller.get_speed();
                let target_speed = 130.0_f32.min(current_speed + 30.0); // Speed up but cap at 130
                
                // Check if other car is stopped
                if other_car.speed_controller.get_speed() < 1.0 {
                    // Other car stopped - trigger emergency brake if we can't resolve
                    if target_speed <= current_speed {
                        // Can't speed up enough - emergency brake
                        cars_to_adjust.push((*car_id, 0.0, false));
                    } else {
                        cars_to_adjust.push((*car_id, target_speed, true));
                    }
                } else {
                    cars_to_adjust.push((*car_id, target_speed, true));
                }
            } else if car_priority > other_priority {
                // This car has lower priority - slow down
                let current_speed = car.speed_controller.get_speed();
                let target_speed = 0.0_f32.max(current_speed - 30.0); // Slow down but not below 0
                cars_to_adjust.push((*car_id, target_speed, false));
            }
        }
        
        // Second pass: apply adjustments
        for (car_id, target_speed, is_speedup) in &cars_to_adjust {
            if let Some(car) = self.cars.iter_mut().find(|c| c.id == *car_id) {
                // Skip if car has priority boost (priority boost overrides predictive adjustment)
                if car.has_priority_boost {
                    continue;
                }
                
                let current_speed = car.speed_controller.get_speed();
                
                // Save original speed if first time adjusting
                if !car.has_predictive_adjustment {
                    car.original_speed_before_prediction = current_speed;
                    car.has_predictive_adjustment = true;
                }
                
                car.predictive_target_speed = *target_speed;
                
                // Gradually adjust speed using max_accel
                let speed_diff = target_speed - current_speed;
                let max_accel = car.dynamic_window.max_accel;
                let speed_change = speed_diff.signum() * max_accel * dt;
                
                let new_speed = if speed_diff.abs() < speed_change.abs() {
                    *target_speed
                } else {
                    current_speed + speed_change
                };
                
                car.speed_controller.v_target = new_speed;
                
                if *is_speedup {
                    println!("PREDICTIVE ADJUSTMENT: Car {} speeding up to {:.1} (target: {:.1}) to avoid conflict", car_id, new_speed, target_speed);
                } else if *target_speed > 0.0 {
                    println!("PREDICTIVE ADJUSTMENT: Car {} slowing down to {:.1} (target: {:.1}) to avoid conflict", car_id, new_speed, target_speed);
                } else {
                    println!("PREDICTIVE ADJUSTMENT: Car {} emergency brake (unsolvable conflict)", car_id);
                }
                
                adjustments_made = true;
            }
        }
        
        // Third pass: recalculate conflicts and recurse if needed
        if adjustments_made {
            // Recursively check for new conflicts
            let new_adjustments = self.apply_predictive_speed_adjustments_recursive(dt, prediction_time, depth + 1, max_depth);
            adjustments_made = adjustments_made || new_adjustments;
        }
        
        adjustments_made
    }
}

