// Radar system for detecting cars and conflicts in intersection

use crate::car::Car;
use crate::collision::Hitbox;
use crate::path::Waypoint;
use crate::types::{Direction, PathType, Priority, CAR_WIDTH, CAR_HEIGHT};

pub struct DetectedCar {
    pub car_id: u32,
    pub position: (f32, f32),
    pub velocity: (f32, f32),
    pub direction: Direction,
    pub entry_time: f32, // When they entered intersection
    pub path_type: PathType, // straight, left_turn, right_turn
}

pub struct RadarSystem {
    pub intersection_bounds: (f32, f32, f32, f32), // x_min, y_min, x_max, y_max
    pub detected_cars: Vec<DetectedCar>,
}

impl RadarSystem {
    pub fn new() -> Self {
        Self {
            intersection_bounds: (325.0, 360.0, 675.0, 700.0),
            detected_cars: Vec::new(),
        }
    }

    pub fn detect_cars(&mut self, cars: &[Car]) {
        self.detected_cars.clear();
        
        for car in cars {
            if car.active && self.is_in_intersection(car.pos) {
                let detected_car = DetectedCar {
                    car_id: car.id,
                    position: car.pos,
                    velocity: self.calculate_velocity(car),
                    direction: self.get_car_direction(car),
                    entry_time: 0.0, // Updated by CarManager
                    path_type: self.determine_path_type(car),
                };
                self.detected_cars.push(detected_car);
            }
        }
    }

    pub fn calculate_priority(&self, car1: &DetectedCar, car2: &DetectedCar) -> (Priority, Priority) {
        // Right turns always win
        if car1.path_type == PathType::RightTurn && car2.path_type != PathType::RightTurn {
            return (Priority::High, Priority::Low);
        }
        if car2.path_type == PathType::RightTurn && car1.path_type != PathType::RightTurn {
            return (Priority::Low, Priority::High);
        }
        
        // Otherwise, first to arrive gets priority
        // entry_time now represents time_to_arrive (smaller = sooner arrival)
        if car1.entry_time < car2.entry_time {
            (Priority::High, Priority::Low)
        } else if car1.entry_time > car2.entry_time {
            (Priority::Low, Priority::High)
        } else {
            // Same arrival time - use position as tiebreaker (closer gets priority)
            (Priority::High, Priority::Low)
        }
    }

    pub fn is_in_intersection(&self, pos: (f32, f32)) -> bool {
        pos.0 >= self.intersection_bounds.0 && pos.0 <= self.intersection_bounds.2 &&
        pos.1 >= self.intersection_bounds.1 && pos.1 <= self.intersection_bounds.3
    }
    
    pub fn calculate_velocity(&self, car: &Car) -> (f32, f32) {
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
    
    pub fn get_car_direction(&self, car: &Car) -> Direction {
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
    
    pub fn determine_path_type(&self, car: &Car) -> PathType {
        if car.path.waypoints().len() < 2 {
            return PathType::Straight;
        }
        
        let waypoints = car.path.waypoints();
        
        // Get the first two waypoints to determine initial direction
        let start = &waypoints[0];
        let second = &waypoints[1];
        
        // Get the last two waypoints to determine final direction
        let last = &waypoints[waypoints.len() - 1];
        let second_last = &waypoints[waypoints.len() - 2];
        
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

    pub fn detect_conflicts(&self, prediction_time: f32) -> Vec<(u32, u32)> {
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
        
        // Determine width multiplier based on intersection presence
        // Use 2x width if in intersection, 1.5x otherwise
        let car1_in_intersection = self.is_in_intersection(car1.position);
        let car2_in_intersection = self.is_in_intersection(car2.position);
        let width1 = if car1_in_intersection { CAR_WIDTH * 2.0 } else { CAR_WIDTH * 1.5 };
        let width2 = if car2_in_intersection { CAR_WIDTH * 2.0 } else { CAR_WIDTH * 1.5 };
        
        // Create radar hitboxes for both cars
        let hitbox1 = Hitbox {
            center: car1.position,
            width: width1,
            height: CAR_HEIGHT * 2.0,  // 2x height
            rotation: rotation1,
        };
        
        let hitbox2 = Hitbox {
            center: car2.position,
            width: width2,
            height: CAR_HEIGHT * 2.0,  // 2x height
            rotation: rotation2,
        };
        
        // Predict future positions
        let future_hitbox1 = hitbox1.predict_position(car1.velocity, time_ahead);
        let future_hitbox2 = hitbox2.predict_position(car2.velocity, time_ahead);
        
        // Check for intersection
        future_hitbox1.sat_intersect(&future_hitbox2)
    }
    
    fn calculate_rotation(&self, velocity: (f32, f32)) -> f32 {
        // Calculate rotation angle from velocity vector
        let distance = (velocity.0 * velocity.0 + velocity.1 * velocity.1).sqrt();
        
        if distance > 0.0 {
            let direction = (velocity.0 / distance, velocity.1 / distance);
            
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
                velocity.1.atan2(velocity.0)
            }
        } else {
            0.0
        }
    }
    
    pub fn calculate_distance_to_conflict(&self, car_pos: (f32, f32)) -> f32 {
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
    
    // Calculate conflict point between two paths (where they intersect)
    // Returns the conflict point if paths intersect within intersection bounds, None otherwise
    pub fn calculate_conflict_point(&self, car1: &Car, car2: &Car) -> Option<(f32, f32)> {
        let waypoints1 = car1.path.waypoints();
        let waypoints2 = car2.path.waypoints();
        
        // Check each segment of path1 against each segment of path2
        for i in 0..waypoints1.len().saturating_sub(1) {
            let p1_start = &waypoints1[i];
            let p1_end = &waypoints1[i + 1];
            
            for j in 0..waypoints2.len().saturating_sub(1) {
                let p2_start = &waypoints2[j];
                let p2_end = &waypoints2[j + 1];
                
                // Check if line segments intersect
                if let Some(intersection) = self.line_segment_intersection(
                    (p1_start.x, p1_start.y),
                    (p1_end.x, p1_end.y),
                    (p2_start.x, p2_start.y),
                    (p2_end.x, p2_end.y),
                ) {
                    // Check if intersection is within intersection bounds
                    if self.is_in_intersection(intersection) {
                        return Some(intersection);
                    }
                }
            }
        }
        
        None
    }
    
    // Calculate intersection point of two line segments
    // Returns None if segments don't intersect
    fn line_segment_intersection(
        &self,
        p1: (f32, f32),
        p2: (f32, f32),
        p3: (f32, f32),
        p4: (f32, f32),
    ) -> Option<(f32, f32)> {
        let (x1, y1) = p1;
        let (x2, y2) = p2;
        let (x3, y3) = p3;
        let (x4, y4) = p4;
        
        let denom = (x1 - x2) * (y3 - y4) - (y1 - y2) * (x3 - x4);
        
        // Lines are parallel
        if denom.abs() < 1e-6 {
            return None;
        }
        
        let t = ((x1 - x3) * (y3 - y4) - (y1 - y3) * (x3 - x4)) / denom;
        let u = -((x1 - x2) * (y1 - y3) - (y1 - y2) * (x1 - x3)) / denom;
        
        // Check if intersection is within both segments
        if t >= 0.0 && t <= 1.0 && u >= 0.0 && u <= 1.0 {
            let x = x1 + t * (x2 - x1);
            let y = y1 + t * (y2 - y1);
            Some((x, y))
        } else {
            None
        }
    }
    
    // Calculate distance from car position to conflict point
    // Uses direct Euclidean distance for simplicity
    pub fn calculate_distance_to_conflict_point(&self, car: &Car, conflict_point: (f32, f32)) -> f32 {
        let car_pos = car.pos;
        let dx = conflict_point.0 - car_pos.0;
        let dy = conflict_point.1 - car_pos.1;
        (dx * dx + dy * dy).sqrt()
    }
}

