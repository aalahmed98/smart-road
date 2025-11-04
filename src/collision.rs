// Collision detection using Separating Axis Theorem (SAT)

use crate::types::{CAR_WIDTH, CAR_HEIGHT};

#[derive(Clone)]
pub struct Hitbox {
    pub center: (f32, f32),
    pub width: f32,
    pub height: f32,
    pub rotation: f32, // in radians
}

impl Hitbox {
    pub fn new(center: (f32, f32), width: f32, height: f32, rotation: f32) -> Self {
        Self {
            center,
            width,
            height,
            rotation,
        }
    }

    pub fn from_car_position(pos: (f32, f32), rotation: f32) -> Self {
        Self::new(pos, CAR_WIDTH, CAR_HEIGHT, rotation)
    }
    
    pub fn from_car_vision(pos: (f32, f32), rotation: f32) -> Self {
        // 50% bigger hitbox for vision/prediction
        Self::new(pos, CAR_WIDTH * 2.5, CAR_HEIGHT * 2.5, rotation)
    }
    
    pub fn from_car_radar(pos: (f32, f32), rotation: f32) -> Self {
        // Radar hitbox: 1.5x width, 2x height (outside intersection)
        Self::new(pos, CAR_WIDTH * 1.5, CAR_HEIGHT * 2.0, rotation)
    }
    
    pub fn from_car_radar_intersection(pos: (f32, f32), rotation: f32) -> Self {
        // Radar hitbox: 2x width, 2x height (inside intersection)
        Self::new(pos, CAR_WIDTH * 2.5, CAR_HEIGHT * 2.5, rotation)
    }

    pub fn predict_position(&self, velocity: (f32, f32), time_ahead: f32) -> Hitbox {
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
    
    pub fn sat_intersect(&self, other: &Hitbox) -> bool {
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
    
    pub fn get_corners(&self) -> Vec<(f32, f32)> {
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

pub struct ConflictDetector {
    pub prediction_time: f32,
}

impl ConflictDetector {
    pub fn new(prediction_time: f32) -> Self {
        Self { prediction_time }
    }
}

