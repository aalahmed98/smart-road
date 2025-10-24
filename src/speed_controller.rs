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
            v_min: 60.0,
            v_max: 220.0,
            a_accel: 500.0,
            a_brake: -800.0,
            v_target: initial_speed,
            current_speed: initial_speed,
        }
    }
    
    pub fn update(&mut self, dt: f32) {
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
    
    pub fn get_speed(&self) -> f32 {
        self.current_speed
    }

    pub fn update_with_yield(&mut self, dt: f32, warning_state: WarningState) {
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
