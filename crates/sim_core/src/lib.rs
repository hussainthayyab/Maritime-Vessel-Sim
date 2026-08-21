// Pose2D stores where the vessel is on a 2D flat harbour map
#[derive(Debug, Clone, Copy)]
pub struct Pose2D {
    // Distance North in metres
    pub north_m: f64,
    // Distance East in metres
    pub east_m: f64,
    // Compass direction angle in radians (0.0 = pointing directly North)
    pub heading_rad: f64,
}

impl Pose2D {
    // Helper function to create a new position marker
    pub fn new(north_m: f64, east_m: f64, heading_rad: f64) -> Self {
        Self { north_m, east_m, heading_rad }
    }
}

// Velocity3DOF tracks the 3 primary movements of a vessel on the water
#[derive(Debug, Clone, Copy)]
pub struct Velocity3DOF {
    // Surge: forward and reverse speed (metres per second)
    pub surge_u: f64,
    // Sway: sideways drift speed (metres per second)
    pub sway_v: f64,
    // Yaw rate: rotational turning speed (radians per second)
    pub yaw_rate_r: f64,
}

impl Velocity3DOF {
    // Helper function to create a stationary vessel (zero speed)
    pub fn stationary() -> Self {
        Self { surge_u: 0.0, sway_v: 0.0, yaw_rate_r: 0.0 }
    }
}