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
    // Intersection capacity management
    pub intersection_capacity: usize,
	// Spawn rate limiting
	pub last_spawn_instant: Option<std::time::Instant>,
	pub min_spawn_interval: std::time::Duration,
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
            // Intersection capacity management
            intersection_capacity: 4,
			// Spawn rate limiting
			last_spawn_instant: None,
			min_spawn_interval: std::time::Duration::from_millis(333), // 4 cars per second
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
        // Remove inactive cars first
        self.cars.retain(|car| car.active);
        
        // DEBUG: Print car count and positions every 60 frames
        static mut FRAME_COUNT: u32 = 0;
        unsafe {
            FRAME_COUNT += 1;
            if FRAME_COUNT % 60 == 0 {
                println!("\n=== DEBUG: {} active cars ===", self.cars.len());
                for car in &self.cars {
                    println!("Car {}: pos=({:.1}, {:.1}), speed={:.1}, v_target={:.1}, active={}, has_passed={}",
                        car.id, car.pos.0, car.pos.1, car.speed_controller.get_speed(), 
                        car.speed_controller.v_target, car.active, car.has_passed_intersection);
                }
            }
        }
        
        // Track intersection entry times and when cars have passed through
        for car in &mut self.cars {
            if car.active {
                if self.radar_system.is_in_intersection(car.pos) {
                    // Car is inside intersection
                    if car.intersection_entry_time == 0.0 {
                        // Just entered - record entry time
                        car.intersection_entry_time = std::time::SystemTime::now()
                            .duration_since(std::time::UNIX_EPOCH)
                            .unwrap_or_default()
                            .as_secs_f32();
                        // Reset the passed flag when entering
                        car.has_passed_intersection = false;
                    }
                } else {
                    // Car is outside intersection
                    if car.intersection_entry_time > 0.0 {
                        // Car was inside before, now it's outside - it has passed through
                        if !car.has_passed_intersection {
                            car.has_passed_intersection = true;
                        }
                        // Reset entry time when exiting
                        car.intersection_entry_time = 0.0;
                    }
                }
            }
        }
        
        // Only count cars that are actually IN the intersection
        let cars_in_intersection: Vec<u32> = self.cars.iter()
            .filter(|car| car.active && car.is_in_intersection() && !car.has_passed_intersection)
            .map(|car| car.id)
            .collect();
        
        let intersection_full = cars_in_intersection.len() >= self.intersection_capacity;
        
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

        // PHASE J: Emergency full stop and queue propagation inside intersection
        // 1) Base hard stop: low-priority cars with Red warning inside intersection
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
                            println!("KICKSTART: Car {} genuinely stuck at ({:.1}, {:.1}), no car ahead, restarting...",
                                self.cars[i].id, self.cars[i].pos.0, self.cars[i].pos.1);
                            self.cars[i].speed_controller.v_target = self.cars[i].speed_controller.v_max;
                            self.cars[i].speed_controller.current_speed = 20.0;
                        }
                    }
                }
            }
        }
        
        for i in 0..self.cars.len() {
            if self.cars[i].active {
                // Apply PHASE J stop: if this car is hard-stopped, hold at 0 speed this frame
                if hard_stopped[i] {
                    println!("DEBUG: Car {} hard-stopped at pos ({:.1}, {:.1})", self.cars[i].id, self.cars[i].pos.0, self.cars[i].pos.1);
                    self.cars[i].speed_controller.v_target = 0.0;
                    self.cars[i].speed_controller.update(dt);
                    // Do not move this car further this frame
                    continue;
                }
                // CARS THAT HAVE PASSED THROUGH INTERSECTION - just drive normally, no restrictions
                if self.cars[i].has_passed_intersection {
                    // Car already cleared intersection - reset speed target and use normal path following
                    self.cars[i].speed_controller.v_target = self.cars[i].speed_controller.v_max;
                    self.cars[i].update(dt);
                } else {
                    // Car hasn't passed yet - apply collision avoidance
                    let is_approaching_and_blocked = !self.cars[i].has_passed_intersection 
                        && !self.cars[i].is_in_intersection() 
                        && self.is_approaching_intersection(&self.cars[i])
                        && intersection_full;
                    
                    if is_approaching_and_blocked {
                        // Car is approaching intersection but it's full - stop it
                        println!("DEBUG: Stopping car {} at pos ({:.1}, {:.1}), distance {} from intersection (capacity full: {}/{})",
                            self.cars[i].id, self.cars[i].pos.0, self.cars[i].pos.1,
                            self.radar_system.calculate_distance_to_conflict(self.cars[i].pos),
                            cars_in_intersection.len(),
                            self.intersection_capacity);
                        self.cars[i].speed_controller.v_target = 0.0;
                        self.cars[i].speed_controller.update(dt);
                    } else {
                        // Intersection is NOT full - ensure car can proceed if it was previously stopped
                        // Check if car was stopped due to intersection capacity (not spacing)
                        let was_stopped_for_capacity = self.cars[i].speed_controller.v_target == 0.0 
                            && self.is_approaching_intersection(&self.cars[i])
                            && !self.cars[i].is_in_intersection();
                        if was_stopped_for_capacity {
                            // Was stopped due to capacity, but intersection now has space - resume immediately
                            println!("Resuming car {} (intersection has space: {}/{})", 
                                self.cars[i].id, 
                                cars_in_intersection.len(), 
                                self.intersection_capacity);
                            self.cars[i].speed_controller.v_target = self.cars[i].speed_controller.v_max;
                        }
                        
                        // PHASE I: Multi-Layer Hybrid Integration System
                        // Special case: Car was just resumed - use normal update to get it moving
                        if was_stopped_for_capacity {
                            self.cars[i].update(dt);
                        } else {
                            // Layer 1: Emergency brake takes ABSOLUTE HIGHEST PRIORITY
                            // Checks for imminent collision (TTC < 1.0s) both inside and approaching intersection
                            if self.cars[i].check_emergency_braking(&all_cars_data) {
                                self.cars[i].apply_emergency_brake(dt);
                            } else {
                                // Layer 2: UNIVERSAL SAFE SPACING - applies to ALL cars at ALL times
                                let mut spacing_applied = false;
                                if !self.cars[i].is_in_intersection() {
                                    // Apply spacing to ALL cars not in intersection (including those at spawn)
                                    self.apply_safe_spacing(i, dt, cars_in_intersection.len());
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
                                        // Outside intersection - update speed and move
                                        if let Some((tx, ty)) = target_pos {
                                            self.cars[i].speed_controller.update_with_yield(dt, warning_state);
                                            let move_distance = self.cars[i].speed_controller.get_speed() * dt;
                                            let dx = tx - self.cars[i].pos.0;
                                            let dy = ty - self.cars[i].pos.1;
                                            let distance = (dx * dx + dy * dy).sqrt();
                                            
                                            if distance > 5.0 {
                                                let move_ratio = (move_distance / distance).min(1.0);
                                                self.cars[i].pos.0 += dx * move_ratio;
                                                self.cars[i].pos.1 += dy * move_ratio;
                                            }
                                        }
                                    }
                                }
                                
                                // Layer 4: RVO velocity for smooth avoidance (only inside intersection)
                                if self.cars[i].is_in_intersection() {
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
                                            // Move based on current speed (which spacing logic set)
                                            let move_distance = self.cars[i].speed_controller.get_speed() * dt;
                                            let move_ratio = (move_distance / distance).min(1.0);
                                            self.cars[i].pos.0 += dx * move_ratio;
                                            self.cars[i].pos.1 += dy * move_ratio;
                                            
                                            // Track distance traveled
                                            let distance_moved = move_ratio * distance;
                                            self.cars[i].distance_traveled += distance_moved;
                                        } else {
                                            // Close to waypoint - advance to next
                                            if !self.cars[i].path.advance_to_next() {
                                                self.cars[i].active = false;
                                            }
                                        }
                                    }
                                } else {
                                    // Normal path following when no special conditions apply
                                    // Use the car's update method
                                    let update_result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
                                        self.cars[i].update(dt)
                                    }));
                                    if update_result.is_err() {
                                        println!("Car {} update failed, skipping", self.cars[i].id);
                                    }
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
        
        // Process each conflict
        for (car1_id, car2_id) in conflicts {
            if let (Some(car1), Some(car2)) = (
                self.cars.iter().find(|c| c.id == car1_id),
                self.cars.iter().find(|c| c.id == car2_id)
            ) {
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
                
                // Set yielding status and warning states based on priority and distance
                if let Some(car1) = self.cars.iter_mut().find(|c| c.id == car1_id) {
                    if priority1 == Priority::Low {
                        car1.is_yielding = true;
                        let distance = self.radar_system.calculate_distance_to_conflict(car1.pos);
                        car1.conflict_distance = distance;
                        
                        // Outside intersection: only gentle pre-brake (Green). Inside: allow strong slow (Red).
                        let inside = self.radar_system.is_in_intersection(car1.pos);
                        if inside {
                            if distance <= 100.0 {
                                car1.warning_state = WarningState::Red;
                            } else if distance <= 200.0 {
                                car1.warning_state = WarningState::Green;
                            }
                        } else {
                            if distance <= 200.0 {
                                car1.warning_state = WarningState::Green;
                            }
                        }
                        
                        println!("Car {} is yielding, distance: {:.1}px, warning: {:?}", car1.id, distance, car1.warning_state);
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
                        let distance = self.radar_system.calculate_distance_to_conflict(car2.pos);
                        car2.conflict_distance = distance;
                        
                        // Outside intersection: only gentle pre-brake (Green). Inside: allow strong slow (Red).
                        let inside = self.radar_system.is_in_intersection(car2.pos);
                        if inside {
                            if distance <= 100.0 {
                                car2.warning_state = WarningState::Red;
                            } else if distance <= 200.0 {
                                car2.warning_state = WarningState::Green;
                            }
                        } else {
                            if distance <= 200.0 {
                                car2.warning_state = WarningState::Green;
                            }
                        }
                        
                        println!("Car {} is yielding, distance: {:.1}px, warning: {:?}", car2.id, distance, car2.warning_state);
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
        
        // RULE 1: Check if intersection is full OR not car's turn to enter
        // If so, stop at intersection boundary (when approaching)
        let is_approaching = self.is_approaching_intersection(car);
        let intersection_full = cars_in_intersection_count >= self.intersection_capacity;
        let is_yielding = car.is_yielding; // Car is yielding = not its turn
        
        if is_approaching && (intersection_full || is_yielding) {
            // Stop at intersection boundary
            let car = &mut self.cars[car_index];
            if car.speed_controller.v_target > 0.0 {
                println!("INTERSECTION STOP: Car {} stopping at intersection (full: {}, yielding: {})", 
                    car.id, intersection_full, is_yielding);
            }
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
            if car.speed_controller.v_target > 0.0 {
                println!("SPACING STOP: Car {} stopping for stopped car ahead (distance: {:.1}px, safe: {:.1}px)", 
                    car.id, min_distance_to_stopped_car, safe_following_distance);
            }
            car.speed_controller.v_target = 0.0;
            car.speed_controller.update(dt);
            
        } else {
            // No stopped car ahead - continue at normal speed
            // Don't stop for moving cars - they'll clear the intersection
            car.speed_controller.v_target = car.speed_controller.v_max;
            car.speed_controller.update(dt);
        }
    }
    
    // Check if two cars are in the same lane (same direction AND laterally close)
    fn are_cars_aligned(&self, car1: &Car, car2: &Car) -> bool {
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
}

