// Import position and speed data types from our maths crate
use sim_core::{Pose2D, Velocity3DOF};

// Stores all physical properties of our container ship
pub struct Vessel {
    // Current position (North, East) and heading angle
    pub pose: Pose2D,
    // Current velocities: forward (surge), sideways (sway), and turning speed (yaw rate)
    pub velocity: Velocity3DOF,
    // Mass of the vessel in kilograms
    pub mass_kg: f64,
    // Linear water drag opposing forward movement
    pub drag_linear: f64,
    // Quadratic water drag that increases as the ship moves faster
    pub drag_quadratic: f64,
    // Rotational drag: how much water resists the ship turning
    pub rotational_drag: f64,
}

impl Vessel {
    // Creates a standard container vessel pointing North (0.0 radians)
    pub fn new_standard_vessel() -> Self {
        Self {
            pose: Pose2D::new(0.0, 0.0, 0.0),
            velocity: Velocity3DOF::stationary(),
            mass_kg: 50_000.0,
            drag_linear: 2_500.0,
            drag_quadratic: 1_200.0,
            rotational_drag: 15_000.0,
        }
    }

    // Advances the physics by a tiny fraction of a second (dt_seconds)
    pub fn step(&mut self, thrust_newtons: f64, rudder_angle_rad: f64, dt_seconds: f64) {
        // 1. Forward physics: engine thrust minus water drag gives net forward force
        let forward_speed = self.velocity.surge_u;
        let drag_force = (self.drag_linear * forward_speed)
            + (self.drag_quadratic * forward_speed * forward_speed.abs());
        let net_forward_force = thrust_newtons - drag_force;

        // Newton's Second Law: Acceleration = Force / Mass
        let surge_accel = net_forward_force / self.mass_kg;
        self.velocity.surge_u += surge_accel * dt_seconds;

        // 2. Turning physics: water passing over the angled rudder generates turning torque
        let turning_torque = forward_speed * rudder_angle_rad * 20_000.0;
        let drag_torque = self.velocity.yaw_rate_r * self.rotational_drag;
        let net_torque = turning_torque - drag_torque;

        // Update how fast the ship is spinning (yaw rate)
        let yaw_accel = net_torque / 100_000.0;
        self.velocity.yaw_rate_r += yaw_accel * dt_seconds;

        // 3. Update the compass heading angle
        self.pose.heading_rad += self.velocity.yaw_rate_r * dt_seconds;

        // 4. Update coordinates on the harbour grid using basic trigonometry
        let north_speed = self.velocity.surge_u * self.pose.heading_rad.cos();
        let east_speed = self.velocity.surge_u * self.pose.heading_rad.sin();

        self.pose.north_m += north_speed * dt_seconds;
        self.pose.east_m += east_speed * dt_seconds;
    }
}