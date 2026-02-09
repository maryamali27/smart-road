// Lane configuration for the intersection



use std::collections::HashMap;

use crate::path::{Path, Waypoint};

use crate::types::Direction;



// Directional lane system - 4 directions, 3 lanes each = 12 total lanes

pub fn create_directional_lanes() -> HashMap<Direction, Vec<Path>> {

    let mut lanes = HashMap::new();

    

    // North direction (enters from bottom visually) - Up arrow

    let north_lanes = vec![

        // left turn (leftmost lane, x=430, exits west into bottom west lane)

        Path::new(vec![

            Waypoint { x: 430.0, y: -100.0 },

            Waypoint { x: 430.0, y: 630.0 },

            Waypoint { x: -100.0, y: 630.0 },

        ], false),



        // straight path (middle lane, x=480)

        Path::new(vec![

            Waypoint { x: 480.0, y: -100.0 },

            Waypoint { x: 480.0, y: 100.0 },

            Waypoint { x: 480.0, y: 1100.0 },

        ], false),



        // right turn (rightmost lane, x=530, exits east into bottom east lane)

        Path::new(vec![

            Waypoint { x: 530.0, y: -100.0 },

            Waypoint { x: 530.0, y: 470.0 },

            Waypoint { x: 1200.0, y: 470.0 },

        ], false),

    ];

    lanes.insert(Direction::North, north_lanes);

    

    // South direction (enters from top visually) - Down arrow

    let south_lanes = vec![

        // right turn (leftmost lane, x=270, exits west into top west lane)

        Path::new(vec![

            Waypoint { x: 270.0, y: 1100.0 },

            Waypoint { x: 270.0, y: 740.0 },

            Waypoint { x: -100.0, y: 740.0 },

        ], false),



        // straight (middle lane, x=320)

        Path::new(vec![

            Waypoint { x: 320.0, y: 1100.0 },

            Waypoint { x: 320.0, y: 500.0 },

            Waypoint { x: 320.0, y: -100.0 },

        ], false),



        // left turn (rightmost lane, x=370, exits east into top east lane)

        Path::new(vec![

            Waypoint { x: 370.0, y: 1100.0 },

            Waypoint { x: 370.0, y: 570.0 },

            Waypoint { x: 1100.0, y: 570.0 },

        ], false),

    ];

    lanes.insert(Direction::South, south_lanes);

    

    // East direction (West to East) - Right arrow

    let east_lanes = vec![

        // left

        Path::new(vec![

            Waypoint { x: -100.0, y: 570.0 }, // Start off-screen left

            Waypoint { x: 430.0, y: 570.0 },  // Enter screen

            Waypoint { x: 430.0, y: 1100.0 }, // Exit south in correct lane

        ], false),

        

        // straight

        Path::new(vec![

            Waypoint { x: -100.0, y: 520.0 }, // Start off-screen left

            Waypoint { x: 900.0, y: 520.0 },  // Enter screen, curve up

            Waypoint { x: 1200.0, y: 520.0 }, // Exit off-screen right

        ], false),

        

        // right

        Path::new(vec![

            Waypoint { x: -100.0, y: 470.0 }, // Start off-screen left

            Waypoint { x: 270.0, y: 470.0 },  // Turn point

            Waypoint { x: 270.0, y: -100.0 }, // Exit south at x=270

        ], false),

    ];

    lanes.insert(Direction::East, east_lanes);

    

    // West direction (East to West) - Left arrow

    let west_lanes = vec![

        // left

        Path::new(vec![

            Waypoint { x: 1100.0, y: 630.0 }, // Start off-screen right

            Waypoint { x: 370.0, y: 630.0 },  // Turn point

            Waypoint { x: 370.0, y: -100.0 }, // Exit south at x=370

        ], false),

        

        // straight

        Path::new(vec![

            Waypoint { x: 1100.0, y: 680.0 }, // Start off-screen right

            Waypoint { x: 100.0, y: 680.0 },  // Enter screen

            Waypoint { x: -200.0, y: 680.0 }, // Exit west

        ], false),

        

        // right

        Path::new(vec![

            Waypoint { x: 1100.0, y: 740.0 }, // Start off-screen right

            Waypoint { x: 530.0, y: 740.0 },  // Enter screen, curve down

            Waypoint { x: 530.0, y: 1100.0 }, // Exit south in correct lane

        ], false),

    ];

    lanes.insert(Direction::West, west_lanes);

    

    lanes

}