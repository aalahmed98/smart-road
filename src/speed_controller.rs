// Speed controller for smooth acceleration and deceleration

use crate::types::WarningState;

#[derive(Debug, Clone)]
pub struct SpeedController {
    pub v_min: f32,
    pub v_max: f32,
    pub a_accel: f32,
    pub a_brake: f32,
    pub v_target: f32,
    pub current_speed: f32,
}

impl SpeedController {
    pub fn new(initial_speed: f32) -> Self {
        Self {
            v_min: 0.0,
            v_max: 100.0,
            a_accel: 100.0,
            a_brake: -1800.0, // Increased braking for faster stops to prevent stacking
            v_target: initial_speed,
            current_speed: initial_speed,
        }
    }
    
    pub fn update(&mut self, dt: f32) {
        // Safety clamp: Ensure v_target never exceeds v_max (defensive programming)
        self.v_target = self.v_target.min(self.v_max).max(self.v_min);
        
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

        // Update speed and clamp to limits (double safety)
        self.current_speed = (self.current_speed + dv_limited)
            .max(self.v_min)
            .min(self.v_max);
    }
    
    pub fn get_speed(&self) -> f32 {
        self.current_speed
    }

    pub fn update_with_yield(&mut self, dt: f32, warning_state: WarningState) {
        match warning_state {
            WarningState::Red => {
                // Red warning: STOP COMPLETELY - car is yielding in conflict
                self.v_target = 0.0; // Complete stop when yielding
            }
            WarningState::Green => {
                // Green warning: slow speed
                self.v_target = 100.0; // gentle pre-brake outside intersection
            }
            WarningState::None => {
                self.v_target = self.v_max;
            }
        }
        // Safety clamp: Ensure v_target never exceeds v_max
        self.v_target = self.v_target.min(self.v_max).max(self.v_min);
        self.update(dt);
    }
}
