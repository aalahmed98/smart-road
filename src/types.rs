// Core type definitions and constants for the traffic simulation

// Car dimensions - shared across all cars
pub const CAR_WIDTH: f32 = 25.0;
pub const CAR_HEIGHT: f32 = 50.0;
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
            SpeedState::Cruise => 150.0,
            SpeedState::Fast => 200.0,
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

