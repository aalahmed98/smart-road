// Path and waypoint management for car navigation

#[derive(Debug, Clone)]
pub struct Waypoint {
    pub x: f32,
    pub y: f32,
}

#[derive(Debug, Clone)]
pub struct Path {
    pub waypoints: Vec<Waypoint>,
    pub current_waypoint: usize,
    pub is_loop: bool,
}

impl Path {
    pub fn new(waypoints: Vec<Waypoint>, is_loop: bool) -> Self {
        Self {
            waypoints,
            current_waypoint: 0,
            is_loop,
        }
    }
    
    pub fn get_current_target(&self) -> Option<&Waypoint> {
        self.waypoints.get(self.current_waypoint)
    }
    
    pub fn advance_to_next(&mut self) -> bool {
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
    
    pub fn is_complete(&self) -> bool {
        !self.is_loop && self.current_waypoint >= self.waypoints.len()
    }
    
    pub fn waypoints(&self) -> &[Waypoint] {
        &self.waypoints
    }
}
