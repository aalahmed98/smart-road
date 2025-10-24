// Lane configuration for the intersection

use std::collections::HashMap;
use crate::path::{Path, Waypoint};
use crate::types::Direction;

// Directional lane system - 4 directions, 3 lanes each = 12 total lanes
pub fn create_directional_lanes() -> HashMap<Direction, Vec<Path>> {
    let mut lanes = HashMap::new();
    
    // North direction (South to North) - Up arrow
    let north_lanes = vec![
        // left turn 
        Path::new(vec![
            Waypoint { x: 525.0, y: -100.0 },
            Waypoint { x: 525.0, y: 550.0 },  
            Waypoint { x: -100.0, y: 550.0 }, 
        ], false),
        
        // straight path
        Path::new(vec![
            Waypoint { x: 575.0, y: -100.0 },
            Waypoint { x: 575.0, y: 100.0 }, 
            Waypoint { x: 575.0, y: 1100.0 }, 
        ], false),
        
        // right turn
        Path::new(vec![
            Waypoint { x: 625.0, y: -100.0 }, 
            Waypoint { x: 625.0, y: 400.0 }, 
            Waypoint { x: 1200.0, y: 400.0 },

        ], false),
    ];
    lanes.insert(Direction::North, north_lanes);
    
    // South direction (North to South) - Down arrow
    let south_lanes = vec![
        // right turn
        Path::new(vec![
            Waypoint { x: 375.0, y: 1100.0 }, 
            Waypoint { x: 375.0, y: 650.0 },  
            Waypoint { x: -100.0, y: 650.0 }, 
        ], false),
        
        // straight
        Path::new(vec![
            Waypoint { x: 425.0, y: 1100.0 }, 
            Waypoint { x: 425.0, y: 500.0 },  
            Waypoint { x: 425.0, y: -100.0 }, 
        ], false),
        
        // left turn
        Path::new(vec![
            Waypoint { x: 475.0, y: 1100.0 }, 
            Waypoint { x: 475.0, y: 500.0 },  
            Waypoint { x: 1100.0, y: 500.0 }, 
        ], false),
    ];
    lanes.insert(Direction::South, south_lanes);
    
    // East direction (West to East) - Right arrow
    let east_lanes = vec![
        // left
        Path::new(vec![
            Waypoint { x: -100.0, y: 500.0 }, // Start off-screen left
            Waypoint { x: 525.0, y: 500.0 },  // Enter screen
            Waypoint { x: 525.0, y: 1100.0 }, // Exit off-screen right
        ], false),
        
        // straight
        Path::new(vec![
            Waypoint { x: -100.0, y: 450.0 }, // Start off-screen left
            Waypoint { x: 900.0, y: 450.0 },  // Enter screen, curve up
            Waypoint { x: 1200.0, y: 450.0 }, // Exit off-screen right
        ], false),
        
        // right
        Path::new(vec![
            Waypoint { x: -100.0, y: 400.0 }, // Start off-screen left
            Waypoint { x: 375.0, y: 400.0 },  // Enter screen, curve down
            Waypoint { x: 375.0, y: -100.0 }, // Exit off-screen right
        ], false),
    ];
    lanes.insert(Direction::East, east_lanes);
    
    // West direction (East to West) - Left arrow
    let west_lanes = vec![
        // left
        Path::new(vec![
            Waypoint { x: 1100.0, y: 550.0 }, // Start off-screen right
            Waypoint { x: 475.0, y: 550.0 },  // Enter screen
            Waypoint { x: 475.0, y: -100.0 }, // Exit off-screen left
        ], false),
        
        // straight
        Path::new(vec![
            Waypoint { x: 1100.0, y: 600.0 }, // Start off-screen right
            Waypoint { x: 100.0, y: 600.0 },  // Enter screen, curve up
            Waypoint { x: -200.0, y: 600.0 }, // Exit off-screen left
        ], false),
        
        // right
        Path::new(vec![
            Waypoint { x: 1100.0, y: 650.0 }, // Start off-screen right
            Waypoint { x: 625.0, y: 650.0 },  // Enter screen, curve down
            Waypoint { x: 625.0, y: 1100.0 }, // Exit off-screen left
        ], false),
    ];
    lanes.insert(Direction::West, west_lanes);
    
    lanes
}

