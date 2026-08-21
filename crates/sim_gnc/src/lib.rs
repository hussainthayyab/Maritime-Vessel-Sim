use sim_core::Pose2D;

// A Waypoint marks a navigation target in the harbour
#[derive(Debug, Clone, Copy)]
pub struct Waypoint {
    pub north_m: f64,
    pub east_m: f64,
}

// Autopilot handles course keeping and reactive collision avoidance
pub struct Autopilot {
    pub target: Waypoint,
    pub steering_gain: f64,
    // Detection zone radius in metres to start evasive action
    pub safety_distance_m: f64,
}

impl Autopilot {
    pub fn new(target: Waypoint) -> Self {
        Self {
            target,
            steering_gain: 1.5,
            safety_distance_m: 45.0,
        }
    }

    // Calculates rudder angle with COLREGS Rule 14 (head-on collision avoidance)
    pub fn calculate_rudder_angle(
        &self,
        current_pose: &Pose2D,
        traffic_pose: Option<&Pose2D>,
    ) -> f64 {
        // 1. Calculate standard heading towards target waypoint
        let delta_north = self.target.north_m - current_pose.north_m;
        let delta_east = self.target.east_m - current_pose.east_m;
        let mut desired_heading = delta_east.atan2(delta_north);

        // 2. Evaluate collision risk if a traffic vessel is detected
        if let Some(traffic) = traffic_pose {
            let d_north = traffic.north_m - current_pose.north_m;
            let d_east = traffic.east_m - current_pose.east_m;
            let distance = (d_north * d_north + d_east * d_east).sqrt();

            // Check if the obstacle is within our safety distance
            if distance < self.safety_distance_m {
                let bearing_to_obstacle = d_east.atan2(d_north);
                let mut relative_bearing = bearing_to_obstacle - current_pose.heading_rad;

                // Normalise angle to [-pi, +pi]
                while relative_bearing > std::f64::consts::PI {
                    relative_bearing -= 2.0 * std::f64::consts::PI;
                }
                while relative_bearing < -std::f64::consts::PI {
                    relative_bearing += 2.0 * std::f64::consts::PI;
                }

                // If obstacle is directly ahead (within a +/- 35 degree cone)
                if relative_bearing.abs() < 0.61 {
                    // Apply rightward steering offset to alter course to starboard
                    let urgency = 1.0 - (distance / self.safety_distance_m);
                    desired_heading += urgency * 0.75;
                }
            }
        }

        // 3. Calculate heading error
        let mut heading_error = desired_heading - current_pose.heading_rad;

        while heading_error > std::f64::consts::PI {
            heading_error -= 2.0 * std::f64::consts::PI;
        }
        while heading_error < -std::f64::consts::PI {
            heading_error += 2.0 * std::f64::consts::PI;
        }

        // 4. Multiply by gain and clamp to 30 degrees maximum rudder
        let rudder_command = heading_error * self.steering_gain;
        rudder_command.clamp(-0.52, 0.52)
    }

    pub fn has_arrived(&self, current_pose: &Pose2D, radius_m: f64) -> bool {
        let delta_north = self.target.north_m - current_pose.north_m;
        let delta_east = self.target.east_m - current_pose.east_m;
        (delta_north * delta_north + delta_east * delta_east) <= (radius_m * radius_m)
    }
}