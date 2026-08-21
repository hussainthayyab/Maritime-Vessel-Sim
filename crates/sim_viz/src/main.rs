use macroquad::prelude::*;
use sim_core::Pose2D;
use sim_gnc::{Autopilot, Waypoint};
use sim_hydro::Vessel;

#[macroquad::main("Autonomous Maritime Vessel Simulation - Port Channel & Collision Avoidance")]
async fn main() {
    // 1. Initialise our autonomous vessel (yellow)
    let mut own_ship = Vessel::new_standard_vessel();

    // 2. Initialise a traffic vessel (red) moving southwards down the fairway
    let mut traffic_pose = Pose2D::new(130.0, 50.0, std::f64::consts::PI);
    let traffic_speed_mps: f64 = 2.2;

    // 3. Set destination waypoint at the end of the channel
    let harbour_buoy = Waypoint { north_m: 160.0, east_m: 50.0 };
    let autopilot = Autopilot::new(harbour_buoy);

    let dt: f64 = 0.05;
    let engine_thrust: f64 = 30_000.0;
    let mut wake_trail: Vec<(f32, f32)> = Vec::new();

    loop {
        // --- PHYSICS & AUTOPILOT UPDATE ---
        if !autopilot.has_arrived(&own_ship.pose, 6.0) {
            // Pass the traffic ship pose to our autopilot for collision checking
            let rudder = autopilot.calculate_rudder_angle(&own_ship.pose, Some(&traffic_pose));
            own_ship.step(engine_thrust, rudder, dt);
        }

        // Move the traffic vessel south along the channel
        if traffic_pose.north_m > -10.0 {
            traffic_pose.north_m -= traffic_speed_mps * dt;
        }

        // --- DRAWING GRAPHICS ---
        clear_background(Color::new(0.06, 0.14, 0.28, 1.0));

        let origin_x: f32 = screen_width() * 0.5 - 120.0;
        let origin_y: f32 = screen_height() - 80.0;
        let scale: f32 = 2.8;

        let to_screen = |north: f64, east: f64| -> (f32, f32) {
            (
                origin_x + (east as f32 * scale),
                origin_y - (north as f32 * scale),
            )
        };

        // 1. Draw Fairway Channel Boundaries (Port = Red line, Starboard = Green line)
        let (p1_x, p1_y) = to_screen(-10.0, 0.0);
        let (p2_x, p2_y) = to_screen(180.0, 0.0);
        let (s1_x, s1_y) = to_screen(-10.0, 100.0);
        let (s2_x, s2_y) = to_screen(180.0, 100.0);

        // Channel lines
        draw_line(p1_x, p1_y, p2_x, p2_y, 2.0, Color::new(0.9, 0.2, 0.2, 0.4));
        draw_line(s1_x, s1_y, s2_x, s2_y, 2.0, Color::new(0.2, 0.9, 0.2, 0.4));

        // Channel boundary markers
        for north in (0..=180).step_by(45) {
            let (bx_p, by_p) = to_screen(north as f64, 0.0);
            let (bx_s, by_s) = to_screen(north as f64, 100.0);
            draw_circle(bx_p, by_p, 4.0, RED);
            draw_circle(bx_s, by_s, 4.0, GREEN);
        }

        // 2. Draw Target Waypoint
        let (buoy_x, buoy_y) = to_screen(harbour_buoy.north_m, harbour_buoy.east_m);
        draw_circle_lines(buoy_x, buoy_y, 14.0, 2.0, GREEN);
        draw_circle(buoy_x, buoy_y, 5.0, GREEN);
        draw_text("DESTINATION", buoy_x + 18.0, buoy_y + 4.0, 16.0, GREEN);

        // 3. Draw Wake Trail
        let (ship_x, ship_y) = to_screen(own_ship.pose.north_m, own_ship.pose.east_m);
        if wake_trail.is_empty() || {
            let last = wake_trail.last().unwrap();
            ((last.0 - ship_x).powi(2) + (last.1 - ship_y).powi(2)) > 10.0
        } {
            wake_trail.push((ship_x, ship_y));
        }

        for i in 1..wake_trail.len() {
            draw_line(
                wake_trail[i - 1].0, wake_trail[i - 1].1,
                wake_trail[i].0, wake_trail[i].1,
                2.0,
                Color::new(0.4, 0.75, 1.0, 0.35),
            );
        }

        // 4. Draw Traffic Vessel (Red)
        let (traf_x, traf_y) = to_screen(traffic_pose.north_m, traffic_pose.east_m);
        let traf_head = traffic_pose.heading_rad as f32;
        draw_triangle(
            Vec2::new(traf_x + 16.0 * traf_head.sin(), traf_y - 16.0 * traf_head.cos()),
            Vec2::new(traf_x - 8.0 * traf_head.cos() - 8.0 * traf_head.sin(), traf_y - 8.0 * traf_head.sin() + 8.0 * traf_head.cos()),
            Vec2::new(traf_x + 8.0 * traf_head.cos() - 8.0 * traf_head.sin(), traf_y + 8.0 * traf_head.sin() + 8.0 * traf_head.cos()),
            RED,
        );
        draw_text("TRAFFIC VESSEL", traf_x + 14.0, traf_y, 14.0, RED);

        // 5. Draw Autonomous Vessel (Yellow)
        let own_head = own_ship.pose.heading_rad as f32;
        draw_triangle(
            Vec2::new(ship_x + 18.0 * own_head.sin(), ship_y - 18.0 * own_head.cos()),
            Vec2::new(ship_x - 9.0 * own_head.cos() - 9.0 * own_head.sin(), ship_y - 9.0 * own_head.sin() + 9.0 * own_head.cos()),
            Vec2::new(ship_x + 9.0 * own_head.cos() - 9.0 * own_head.sin(), ship_y + 9.0 * own_head.sin() + 9.0 * own_head.cos()),
            YELLOW,
        );

        // 6. Heads-Up Display Telemetry
        draw_text("AUTONOMOUS MARITIME VESSEL SIMULATOR", 20.0, 30.0, 20.0, WHITE);
        draw_text(&format!("Speed: {:.1} knots", own_ship.velocity.surge_u * 1.94384), 20.0, 56.0, 16.0, LIGHTGRAY);
        draw_text(&format!("Heading: {:.1} deg", own_ship.pose.heading_rad.to_degrees()), 20.0, 76.0, 16.0, LIGHTGRAY);
        draw_text(&format!("Traffic Distance: {:.1} m", {
            let dn = traffic_pose.north_m - own_ship.pose.north_m;
            let de = traffic_pose.east_m - own_ship.pose.east_m;
            (dn * dn + de * de).sqrt()
        }), 20.0, 96.0, 16.0, LIGHTGRAY);

        if autopilot.has_arrived(&own_ship.pose, 6.0) {
            draw_text("MISSION SUCCESS: DESTINATION REACHED", 20.0, 126.0, 20.0, GREEN);
        }

        next_frame().await;
    }
}