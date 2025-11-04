// Core type definitions and constants for the traffic simulation

// Car dimensions - shared across all cars
pub const CAR_WIDTH: f32 = 20.0;
pub const CAR_HEIGHT: f32 = 40.0;
pub const NEAR_MISS_RADIUS: f32 = 60.0;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Direction {
    North,  // Up arrow - South to North
    South,  // Down arrow - North to South  
    East,   // Right arrow - West to East
    West,   // Left arrow - East to West
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum SpeedState {
    Stop,
    Slow,
    Cruise,
    Fast,
}

impl SpeedState {
    pub fn target_speed(&self) -> f32 {
        match self {
            SpeedState::Stop => 0.0,
            SpeedState::Slow => 80.0,
            SpeedState::Cruise => 130.0,
            SpeedState::Fast => 180.0,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum WarningState {
    None,
    Green,  // 200px away
    Red,    // 100px away
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum CollisionStatus {
    None,
    NearMiss,
    Collision,
}

#[derive(Debug, PartialEq)]
pub enum PathType {
    Straight,
    LeftTurn,
    RightTurn,
}

#[derive(PartialEq)]
pub enum Priority {
    High,    // Right turn or first to arrive
    Medium,  // Straight through
    Low,     // Left turn or later arrival
}

// Simplified Dynamic Window Approach for straight-line movement
#[derive(Debug, Clone)]
pub struct DynamicWindow {
    pub v_min: f32,
    pub v_max: f32,
    pub max_accel: f32,
}

impl DynamicWindow {
    pub fn new() -> Self {
        Self {
            v_min: 0.0,
            v_max: 100.0,  // CRITICAL: Must match SpeedController.v_max (100.0)
            max_accel: 500.0,
        }
    }
    
    // Calculate speed window based on current speed and acceleration limits
    pub fn calculate_speed_window(&self, current_speed: f32, dt: f32, speed_controller: &crate::speed_controller::SpeedController) -> (f32, f32) {
        let v_min = (current_speed - self.max_accel * dt).max(self.v_min);
        let v_max = (current_speed + self.max_accel * dt).min(speed_controller.v_max); // Use speed controller's max
        (v_min, v_max)
    }
}

// Speed candidate for evaluation
#[derive(Debug, Clone)]
pub struct SpeedCandidate {
    pub speed: f32,
    pub score: f32,
    pub path_score: f32,
    pub obstacle_score: f32,
    pub speed_preference: f32,
}

