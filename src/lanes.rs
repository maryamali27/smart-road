// Lane configuration for the intersection



use std::collections::HashMap;

use crate::path::{Path, Waypoint};

use crate::types::Direction;



// Directional lane system - 4 directions, 3 lanes each = 12 total lanes

pub fn create_directional_lanes() -> HashMap<Direction, Vec<Path>> {

    let mut lanes = HashMap::new();

    

    // South direction (enters from bottom visually) - Up arrow

    let north_lanes = vec![
    // left turn (leftmost lane, x=444, exits west into bottom west lane)  // Increased x by an additional 50 (total +100 from original) to shift even more to the right while keeping distances
    Path::new(vec![
        Waypoint { x: 424.0, y: -80.0 },
        Waypoint { x: 424.0, y: 424.0 },
        Waypoint { x: 20.0, y: 424.0 },  // Adjusted exit point accordingly to maintain path logic
    ], false),

    // straight path (middle lane, x=484)  // Increased x by an additional 50 (total +100)
    Path::new(vec![
        Waypoint { x: 484.0, y: -80.0 },
        Waypoint { x: 484.0, y: 80.0 },
        Waypoint { x: 484.0, y: 880.0 },
    ], false),

    // right turn (rightmost lane, x=524, exits east into bottom east lane)  // Increased x by an additional 50 (total +100)
    Path::new(vec![
        Waypoint { x: 544.0, y: -80.0 },
        Waypoint { x: 544.0, y: 266.0 },
        Waypoint { x: 1080.0, y: 266.0 },  // Adjusted exit point accordingly
    ], false),
];

lanes.insert(Direction::North, north_lanes);

    

    // North direction (enters from top visually) - Down arrow
let south_lanes = vec![
    // left turn (leftmost lane, x=266, exits west into top west lane)
    Path::new(vec![
        Waypoint { x: 266.0, y: 880.0 },
        Waypoint { x: 266.0, y: 540.0 },  // Moved down (lower y) for more forward movement
        Waypoint { x: -30.0, y: 540.0 },  // Exit further down
    ], false),

    // straight (middle lane, x=326)
    Path::new(vec![
        Waypoint { x: 326.0, y: 880.0 },
        Waypoint { x: 326.0, y: 200.0 },  // Moved down for more forward movement
        Waypoint { x: 326.0, y: -80.0 },
    ], false),

    // right turn (rightmost lane, x=366, exits east into top east lane)
    Path::new(vec![
        Waypoint { x: 366.0, y: 880.0 },
        Waypoint { x: 366.0, y: 360.0 },  // Moved down for more forward movement
        Waypoint { x: 950.0, y: 360.0 },  // Exit further down
    ], false),
];


    lanes.insert(Direction::South, south_lanes);

    

    // west direction (West to East) - Right arrow

    let east_lanes = vec![
    // left
    Path::new(vec![
        Waypoint { x: -80.0, y: 366.0 },  // Decreased y by an additional 30 (total -90 from original 456) to shift even further up
        Waypoint { x: 430.0, y: 366.0 },  // Decreased y by an additional 30
        Waypoint { x: 430.0, y: 790.0 }, // Decreased y by an additional 30
    ], false),

    // straight
    Path::new(vec![
        Waypoint { x: -80.0, y: 326.0 },  // Decreased y by an additional 30 (total -90 from original 416)
        Waypoint { x: 720.0, y: 326.0 },  // Decreased y by an additional 30
        Waypoint { x: 960.0, y: 326.0 }, // Decreased y by an additional 30
    ], false),

    // right
    Path::new(vec![
    Waypoint { x: -80.0, y: 266.0 },  // Decreased y by an additional 30 (total -90 from original 376)
    Waypoint { x: 256.0, y: 266.0 },  // Increased x by 40 to make the turn closer to the intersection (from 216 to 256)
    Waypoint { x: 256.0, y: -190.0 }, // Adjusted x to match the new turn point for consistency
], false),
];

lanes.insert(Direction::East, east_lanes);

    

// East direction (East to West) - Left arrow
let west_lanes = vec![
    // left
    Path::new(vec![
        Waypoint { x: 880.0, y: 424.0 },  // Decreased y by an additional 30 (total -60 from original 504) to shift further up
        Waypoint { x: 376.0, y: 424.0 },  // Decreased y by an additional 30
        Waypoint { x: 376.0, y: -140.0 }, // Decreased y by an additional 30 to maintain path logic
    ], false),

    // straight
    Path::new(vec![
        Waypoint { x: 880.0, y: 484.0 },  // Decreased y by an additional 30 (total -60 from original 544)
        Waypoint { x: 80.0, y: 484.0 },   // Decreased y by an additional 30
        Waypoint { x: -160.0, y: 484.0 }, // Decreased y by an additional 30
    ], false),

    // right
    Path::new(vec![
        Waypoint { x: 880.0, y: 532.0 },  // Decreased y by an additional 30 (total -60 from original 592)
        Waypoint { x: 544.0, y: 532.0 },  // Decreased y by an additional 30
        Waypoint { x: 544.0, y: 820.0 },  // Decreased y by an additional 30
    ], false),
];

lanes.insert(Direction::West, west_lanes);

    

    lanes

}