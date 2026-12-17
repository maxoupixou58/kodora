//! The simulation: a two-wheeled robot (differential drive) moving in a
//! world, following speed commands. The robot is a disc (a project without
//! parts) or the outline of its parts, with any number of lidars, and
//! encoders on its wheels or not.

use kodora_core::msgs::{Imu, LaserScan, Odometry, Pose, Range, Twist, Vector3};

use crate::error::SimError;
use crate::geometry::{Footprint, Point, wrap_angle};
use crate::lidar::LidarMount;
use crate::rng::Rng;
use crate::servo::Servos;
use crate::world::World;

/// Without a new command for this long (seconds), the robot stops: a
/// safety rule of real robots too.
pub const COMMAND_TIMEOUT: f64 = 0.5;

/// Keyboard commands win over the nodes' commands while they keep coming;
/// this long (seconds) after the last one, the nodes are in control again.
pub const TELEOP_TIMEOUT: f64 = 0.3;

/// Standard deviation of the error of each wheel speed measure, relative to
/// the speed (2 %). It makes the odometry drift, as on a real robot.
const WHEEL_NOISE: f64 = 0.02;

/// Standard deviations of an IMU's errors: its turn (rad/s) and its
/// acceleration (m/s²), of the order of an MPU-6050's.
const GYRO_NOISE: f64 = 0.002;
const ACCEL_NOISE: f64 = 0.02;

/// The shape and limits of the simulated robot.
#[derive(Debug, Clone, PartialEq)]
pub struct RobotConfig {
    /// Its shape seen from above, around the point it turns around.
    pub footprint: Footprint,
    /// Distance between the two wheels (meters).
    pub wheel_separation: f64,
    /// Fastest forward or backward speed (m/s).
    pub max_speed: f64,
    /// Fastest turn (rad/s).
    pub max_turn: f64,
    /// The encoders of its wheels; without them, the robot does not know
    /// where it goes (no odometry).
    pub encoders: Option<Encoders>,
}

impl Default for RobotConfig {
    fn default() -> Self {
        Self {
            footprint: Footprint::Disc { radius: 0.18 },
            wheel_separation: 0.3,
            max_speed: 0.5,
            max_turn: 2.0,
            encoders: Some(Encoders { step: 0.0 }),
        }
    }
}

/// The encoders that count the turns of the wheels.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Encoders {
    /// How far a wheel goes for one count (meters): the odometry moves by
    /// whole counts. 0: it follows the wheels exactly (apart from their
    /// slip).
    pub step: f64,
}

/// The settings of a simulation.
#[derive(Debug, Clone, PartialEq)]
pub struct SimConfig {
    pub robot: RobotConfig,
    /// The lidars of the robot, each with its place.
    pub lidars: Vec<LidarMount>,
    /// Its distance sensors: each a few rays across its field of view, the
    /// closest hit is its measure.
    pub rangers: Vec<LidarMount>,
    /// Its servos, and the parts they turn.
    pub servos: Servos,
    /// Add noise to the lidar and to the odometry, like real sensors.
    pub noise: bool,
    /// Seed of the noise, for reproducible runs; `None`: different each run.
    pub seed: Option<u64>,
}

impl Default for SimConfig {
    fn default() -> Self {
        Self {
            robot: RobotConfig::default(),
            lidars: vec![LidarMount::default()],
            rangers: Vec::new(),
            servos: Servos::default(),
            noise: true,
            seed: None,
        }
    }
}

/// A robot in a world.
#[derive(Debug, Clone)]
pub struct Simulation {
    world: World,
    config: SimConfig,
    rng: Rng,
    /// Simulated time, in seconds since the start.
    time: f64,
    /// Where the robot really is.
    position: Point,
    yaw: f64,
    /// Where the robot thinks it is, from its wheels.
    odom_position: Point,
    odom_yaw: f64,
    /// Speeds measured by the wheels: forward (m/s) and turn (rad/s).
    odom_speed: (f64, f64),
    /// How far each wheel (left, right) went, and how much of it its
    /// encoder counted.
    wheel_travel: (f64, f64),
    counted: (f64, f64),
    /// Last command from the nodes and from the keyboard, with their time.
    command: Option<(Twist, f64)>,
    teleop: Option<(Twist, f64)>,
    touching: bool,
    collisions: u64,
    /// Where each servo is, and the angle it is asked for (radians).
    servo_angles: Vec<f64>,
    servo_targets: Vec<f64>,
    /// How the robot really moves: forward (m/s) and turn (rad/s), and
    /// how fast its forward speed changes (m/s²), for an IMU.
    motion: (f64, f64),
    acceleration: f64,
}

impl Simulation {
    /// Puts the robot at the world's start, after checking that the spot is
    /// free.
    pub fn new(world: World, config: SimConfig) -> Result<Self, SimError> {
        let (start, yaw) = (world.start, world.start_yaw);
        if !world.contains(start) {
            return Err(SimError::StartOutside {
                x: start.x,
                y: start.y,
                width: world.width,
                height: world.height,
            });
        }
        if world.touches(&config.robot.footprint, start, yaw) {
            return Err(SimError::StartBlocked {
                x: start.x,
                y: start.y,
            });
        }
        let rng = config.seed.map_or_else(Rng::from_time, Rng::new);
        let servo_angles = config.servos.starts();
        Ok(Self {
            servo_targets: servo_angles.clone(),
            servo_angles,
            world,
            config,
            rng,
            time: 0.0,
            position: start,
            yaw,
            odom_position: start,
            odom_yaw: yaw,
            odom_speed: (0.0, 0.0),
            wheel_travel: (0.0, 0.0),
            counted: (0.0, 0.0),
            command: None,
            teleop: None,
            touching: false,
            collisions: 0,
            motion: (0.0, 0.0),
            acceleration: 0.0,
        })
    }

    pub fn world(&self) -> &World {
        &self.world
    }

    pub fn config(&self) -> &SimConfig {
        &self.config
    }

    /// Simulated time, in seconds since the start.
    pub fn time(&self) -> f64 {
        self.time
    }

    /// How many times the robot bumped into an obstacle.
    pub fn collisions(&self) -> u64 {
        self.collisions
    }

    /// Puts the robot back at the world's start, stopped, with its odometry
    /// and its bump count reset. Simulated time goes on.
    pub fn reset(&mut self) {
        let (start, yaw) = (self.world.start, self.world.start_yaw);
        self.position = start;
        self.yaw = yaw;
        self.odom_position = start;
        self.odom_yaw = yaw;
        self.odom_speed = (0.0, 0.0);
        self.wheel_travel = (0.0, 0.0);
        self.counted = (0.0, 0.0);
        self.command = None;
        self.teleop = None;
        self.touching = false;
        self.collisions = 0;
        self.servo_angles = self.config.servos.starts();
        self.servo_targets = self.servo_angles.clone();
        self.motion = (0.0, 0.0);
        self.acceleration = 0.0;
    }

    /// Asks the servo `index` to turn to `angle` (radians), within its
    /// travel: it gets there at its speed. Returns the angle it goes to,
    /// `None` if the robot has no such servo.
    pub fn set_servo(&mut self, index: usize, angle: f64) -> Option<f64> {
        let servo = self.config.servos.servos.get(index)?;
        let angle = if angle.is_finite() {
            angle
        } else {
            servo.start
        };
        let target = angle.clamp(servo.min, servo.max);
        self.servo_targets[index] = target;
        Some(target)
    }

    /// Where each servo is now (radians, in the order of
    /// `config().servos`).
    pub fn servo_angles(&self) -> &[f64] {
        &self.servo_angles
    }

    /// A speed command from a node (`/cmd_vel`).
    pub fn set_command(&mut self, command: Twist) {
        self.command = Some((command, self.time));
    }

    /// A speed command from the keyboard, which wins over the nodes.
    pub fn set_teleop(&mut self, command: Twist) {
        self.teleop = Some((command, self.time));
    }

    /// The command the robot follows now.
    fn active_command(&self) -> Twist {
        let fresh = |slot: &Option<(Twist, f64)>, timeout: f64| {
            slot.filter(|(_, time)| self.time - time <= timeout)
                .map(|(command, _)| command)
        };
        fresh(&self.teleop, TELEOP_TIMEOUT)
            .or_else(|| fresh(&self.command, COMMAND_TIMEOUT))
            .unwrap_or_default()
    }

    /// Moves the simulation forward by `dt` seconds.
    pub fn step(&mut self, dt: f64) {
        // Servos turn towards their target at their speed.
        for (index, servo) in self.config.servos.servos.iter().enumerate() {
            let (angle, target) = (self.servo_angles[index], self.servo_targets[index]);
            let most = servo.speed * dt;
            self.servo_angles[index] = angle + (target - angle).clamp(-most, most);
        }
        let robot = &self.config.robot;
        let command = self.active_command();
        let speed = command.linear.x.clamp(-robot.max_speed, robot.max_speed);
        let turn = command.angular.z.clamp(-robot.max_turn, robot.max_turn);

        // Move along the arc, using the heading at the middle of the step.
        let heading = self.yaw + turn * dt / 2.0;
        let target = self.position + Point::from_angle(heading) * (speed * dt);
        let target_yaw = wrap_angle(self.yaw + turn * dt);
        // The robot moves if the place it goes to is free; if not, it still
        // turns on the spot if it can (a disc always can).
        let footprint = &robot.footprint;
        let (moved, turned) = if !self.world.touches(footprint, target, target_yaw) {
            (true, true)
        } else {
            let turned = !self.world.touches(footprint, self.position, target_yaw);
            (false, turned)
        };
        if moved {
            self.position = target;
            self.touching = false;
        } else if !self.touching {
            self.touching = true;
            self.collisions += 1;
        }
        if turned {
            self.yaw = target_yaw;
        }
        self.time += dt;
        let real_speed = if moved { speed } else { 0.0 };
        let real_turn = if turned { turn } else { 0.0 };
        self.acceleration = (real_speed - self.motion.0) / dt;
        self.motion = (real_speed, real_turn);

        // Odometry: integrate the wheel speeds, measured with a small error
        // and counted by the encoders.
        let Some(encoders) = robot.encoders else {
            return;
        };
        let half = robot.wheel_separation / 2.0;
        let (mut left, mut right) = (real_speed - real_turn * half, real_speed + real_turn * half);
        if self.config.noise {
            left *= 1.0 + self.rng.normal(WHEEL_NOISE);
            right *= 1.0 + self.rng.normal(WHEEL_NOISE);
        }
        if encoders.step > 0.0 {
            left = count(
                &mut self.wheel_travel.0,
                &mut self.counted.0,
                left,
                dt,
                encoders.step,
            );
            right = count(
                &mut self.wheel_travel.1,
                &mut self.counted.1,
                right,
                dt,
                encoders.step,
            );
        }
        let odom_speed = (left + right) / 2.0;
        let odom_turn = (right - left) / robot.wheel_separation;
        let odom_heading = self.odom_yaw + odom_turn * dt / 2.0;
        self.odom_position =
            self.odom_position + Point::from_angle(odom_heading) * (odom_speed * dt);
        self.odom_yaw = wrap_angle(self.odom_yaw + odom_turn * dt);
        self.odom_speed = (odom_speed, odom_turn);
    }

    /// Where the robot really is (`/sim/pose`).
    pub fn pose(&self) -> Pose {
        Pose::planar(self.position.x, self.position.y, self.yaw)
    }

    /// Where the robot thinks it is, from its wheels (`/odom`); `None`
    /// without encoders.
    pub fn odometry(&self) -> Option<Odometry> {
        self.config.robot.encoders.map(|_| Odometry {
            pose: Pose::planar(self.odom_position.x, self.odom_position.y, self.odom_yaw),
            twist: Twist::drive(self.odom_speed.0, self.odom_speed.1),
        })
    }

    /// One turn of the lidar number `index` (`/scan`), from where it is on
    /// the robot; `None` if the robot has no such lidar.
    pub fn scan(&mut self, index: usize) -> Option<LaserScan> {
        let mount = self.config.lidars.get(index)?;
        let (position, yaw) = self.place(mount);
        let rng = self.config.noise.then_some(&mut self.rng);
        Some(mount.config.scan(&self.world, position, yaw, rng))
    }

    /// The measure of the distance sensor number `index`: the closest of
    /// its rays, `+inf` when nothing is in its range (as ROS 2 does);
    /// `None` if the robot has no such sensor.
    pub fn range(&mut self, index: usize) -> Option<Range> {
        let mount = self.config.rangers.get(index)?;
        let (position, yaw) = self.place(mount);
        let rng = self.config.noise.then_some(&mut self.rng);
        let scan = mount.config.scan(&self.world, position, yaw, rng);
        let closest = scan.ranges.iter().copied().fold(f64::INFINITY, f64::min);
        Some(Range {
            field_of_view: mount.config.field_of_view,
            min_range: mount.config.range_min,
            max_range: mount.config.range_max,
            range: closest,
        })
    }

    /// What an IMU on the robot measures: its heading (the true one: the
    /// simulated IMU does not drift), how fast it turns, and its
    /// acceleration (forward, and towards the inside of a turn), without
    /// gravity. With noise, as a real one.
    pub fn imu(&mut self) -> Imu {
        let (speed, turn) = self.motion;
        let mut measured = Imu {
            orientation: Vector3 {
                z: self.yaw,
                ..Vector3::default()
            },
            angular_velocity: Vector3 {
                z: turn,
                ..Vector3::default()
            },
            linear_acceleration: Vector3 {
                x: self.acceleration,
                y: speed * turn,
                z: 0.0,
            },
        };
        if self.config.noise {
            measured.angular_velocity.z += self.rng.normal(GYRO_NOISE);
            measured.linear_acceleration.x += self.rng.normal(ACCEL_NOISE);
            measured.linear_acceleration.y += self.rng.normal(ACCEL_NOISE);
        }
        measured
    }

    /// Where a sensor mounted at `mount` is in the world, and where its
    /// angle 0 points; on a servo, where the servo turned it.
    fn place(&self, mount: &LidarMount) -> (Point, f64) {
        let (at, yaw) = if mount.moved_by.is_empty() {
            (mount.at, mount.yaw)
        } else {
            let posed = self
                .config
                .servos
                .pose(&mount.frame, &mount.moved_by, &self.servo_angles);
            (Point::new(posed.origin[0], posed.origin[1]), posed.yaw())
        };
        (self.position + at.rotated(self.yaw), self.yaw + yaw)
    }
}

/// What an encoder counts in one step: the wheel goes `speed × dt` further,
/// the encoder sees whole steps of it. Returns the speed it measures.
fn count(travel: &mut f64, counted: &mut f64, speed: f64, dt: f64, step: f64) -> f64 {
    *travel += speed * dt;
    let now = (*travel / step).floor() * step;
    let moved = now - *counted;
    *counted = now;
    moved / dt
}

#[cfg(test)]
mod tests {
    use std::f64::consts::PI;

    use super::*;

    const DT: f64 = 0.02;

    fn exact() -> SimConfig {
        SimConfig {
            noise: false,
            ..SimConfig::default()
        }
    }

    fn sim_in(world: World, config: SimConfig) -> Simulation {
        Simulation::new(world, config).unwrap()
    }

    /// Sends `command` at every step for `seconds`.
    fn drive(sim: &mut Simulation, command: Twist, seconds: f64) {
        for _ in 0..(seconds / DT).round() as usize {
            sim.set_command(command);
            sim.step(DT);
        }
    }

    fn close(a: f64, b: f64, tolerance: f64) -> bool {
        (a - b).abs() < tolerance
    }

    #[test]
    fn drives_straight_and_turns() {
        let mut sim = sim_in(World::empty(10.0, 10.0), exact());
        drive(&mut sim, Twist::drive(0.5, 0.0), 2.0);
        let pose = sim.pose();
        assert!(close(pose.position.x, 6.0, 1e-6), "{pose:?}");
        assert!(close(pose.position.y, 5.0, 1e-9));
        drive(&mut sim, Twist::drive(0.0, 1.0), 1.5);
        assert!(close(sim.pose().yaw(), 1.5, 1e-6));
        assert!(close(sim.pose().position.x, 6.0, 1e-6));
    }

    /// A robot 0.4 m long and 0.2 m wide, turning around a point 0.1 m from
    /// its back, like a two-wheel robot with its wheels at the back.
    fn long_robot() -> RobotConfig {
        RobotConfig {
            footprint: Footprint::Polygon {
                corners: vec![
                    Point::new(-0.1, -0.1),
                    Point::new(0.3, -0.1),
                    Point::new(0.3, 0.1),
                    Point::new(-0.1, 0.1),
                ],
            },
            ..RobotConfig::default()
        }
    }

    #[test]
    fn a_long_robot_cannot_turn_where_its_nose_would_hit() {
        let mut world = World::empty(4.0, 4.0);
        world.start = Point::new(2.0, 0.2); // its side 0.1 m from the wall y = 0
        let config = SimConfig {
            robot: long_robot(),
            ..exact()
        };
        let mut sim = sim_in(world, config);
        // Turning right swings its nose into the wall: it turns until its
        // corner touches the wall (about 0.36 rad), and it is a bump.
        drive(&mut sim, Twist::drive(0.0, -1.0), 1.0);
        let pose = sim.pose();
        assert_eq!((pose.position.x, pose.position.y), (2.0, 0.2));
        assert!((-0.4..-0.3).contains(&pose.yaw()), "{pose:?}");
        assert_eq!(sim.collisions(), 1);
        let odometry = sim.odometry().unwrap().pose;
        assert!(
            close(odometry.yaw(), pose.yaw(), 1e-9),
            "the wheels stopped too"
        );
        // Turning left takes it away from the wall: it turns freely.
        drive(&mut sim, Twist::drive(0.0, 1.0), 1.0);
        assert!(close(sim.pose().yaw(), pose.yaw() + 1.0, 1e-6));
    }

    #[test]
    fn without_encoders_there_is_no_odometry() {
        let config = SimConfig {
            robot: RobotConfig {
                encoders: None,
                ..RobotConfig::default()
            },
            ..exact()
        };
        let mut sim = sim_in(World::empty(10.0, 10.0), config);
        drive(&mut sim, Twist::drive(0.5, 0.0), 1.0);
        assert_eq!(sim.odometry(), None);
        assert!(close(sim.pose().position.x, 5.5, 1e-6), "it still moves");
    }

    #[test]
    fn encoders_count_whole_steps() {
        let config = SimConfig {
            robot: RobotConfig {
                encoders: Some(Encoders { step: 0.03 }),
                ..RobotConfig::default()
            },
            ..exact()
        };
        let mut sim = sim_in(World::empty(10.0, 10.0), config);
        // 0.5 m/s for 0.1 s: 0.05 m, of which the encoders see one 0.03 m step.
        drive(&mut sim, Twist::drive(0.5, 0.0), 0.1);
        let odometry = sim.odometry().unwrap();
        assert!(close(odometry.pose.position.x, 5.03, 1e-9), "{odometry:?}");
        assert!(close(sim.pose().position.x, 5.05, 1e-9));
        // Over a long way, the counts keep up with the wheels.
        drive(&mut sim, Twist::drive(0.5, 0.0), 2.0);
        let gap = sim.pose().position.x - sim.odometry().unwrap().pose.position.x;
        assert!((-1e-9..0.03).contains(&gap), "gap {gap}");
    }

    #[test]
    fn speed_is_limited() {
        let mut sim = sim_in(World::empty(10.0, 10.0), exact());
        drive(&mut sim, Twist::drive(5.0, 0.0), 1.0);
        assert!(close(sim.pose().position.x, 5.5, 1e-6));
    }

    #[test]
    fn stops_at_walls_and_counts_bumps() {
        let mut world = World::empty(4.0, 4.0);
        world.start = Point::new(1.0, 2.0);
        let mut sim = sim_in(world, exact());
        drive(&mut sim, Twist::drive(0.5, 0.0), 10.0);
        let x = sim.pose().position.x;
        assert!(x < 4.0 - 0.18 && x > 3.7, "x = {x}");
        assert_eq!(sim.collisions(), 1);
        // Backing away works, and touching the wall again counts again.
        drive(&mut sim, Twist::drive(-0.5, 0.0), 1.0);
        drive(&mut sim, Twist::drive(0.5, 0.0), 2.0);
        assert_eq!(sim.collisions(), 2);
    }

    #[test]
    fn reset_puts_the_robot_back_at_the_start() {
        let mut world = World::empty(4.0, 4.0);
        world.start = Point::new(1.0, 2.0);
        let mut sim = sim_in(world, exact());
        drive(&mut sim, Twist::drive(0.5, 0.3), 10.0);
        assert!(sim.collisions() > 0);
        sim.reset();
        assert_eq!(sim.pose(), Pose::planar(1.0, 2.0, 0.0));
        assert_eq!(sim.odometry().unwrap().pose, Pose::planar(1.0, 2.0, 0.0));
        assert_eq!(sim.collisions(), 0);
        // The last command is forgotten: the robot stays still.
        sim.step(0.1);
        assert_eq!(sim.pose(), Pose::planar(1.0, 2.0, 0.0));
    }

    #[test]
    fn stops_without_commands() {
        let mut sim = sim_in(World::empty(10.0, 10.0), exact());
        sim.set_command(Twist::drive(0.5, 0.0));
        for _ in 0..100 {
            sim.step(DT);
        }
        // Moved during COMMAND_TIMEOUT only.
        assert!(close(
            sim.pose().position.x,
            5.0 + 0.5 * COMMAND_TIMEOUT,
            0.02
        ));
    }

    #[test]
    fn keyboard_wins_then_gives_control_back() {
        let mut sim = sim_in(World::empty(10.0, 10.0), exact());
        for _ in 0..50 {
            sim.set_command(Twist::drive(0.5, 0.0));
            sim.set_teleop(Twist::drive(0.0, 1.0));
            sim.step(DT);
        }
        assert!(close(sim.pose().position.x, 5.0, 1e-9));
        assert!(close(sim.pose().yaw(), 1.0, 1e-6));
        drive(&mut sim, Twist::drive(0.5, 0.0), 1.0);
        assert!(sim.pose().position.x > 5.0);
    }

    #[test]
    fn odometry_drifts_a_little_with_noise() {
        let world = World::empty(10.0, 10.0);
        let mut exact_sim = sim_in(world.clone(), exact());
        let noisy_config = SimConfig {
            seed: Some(3),
            ..SimConfig::default()
        };
        let mut noisy_sim = sim_in(world, noisy_config);
        for sim in [&mut exact_sim, &mut noisy_sim] {
            drive(sim, Twist::drive(0.4, 0.3), 8.0);
        }
        assert_eq!(exact_sim.odometry().unwrap().pose, exact_sim.pose());
        let truth = noisy_sim.pose().position;
        let odom = noisy_sim.odometry().unwrap().pose.position;
        let error = ((truth.x - odom.x).powi(2) + (truth.y - odom.y).powi(2)).sqrt();
        assert!(error > 0.0 && error < 0.1, "odometry error {error} m");
    }

    #[test]
    fn scan_follows_the_robot() {
        let mut world = World::empty(10.0, 4.0);
        world.start = Point::new(1.0, 2.0);
        world.start_yaw = PI; // facing the wall at x = 0
        let mut sim = sim_in(world, exact());
        let scan = sim.scan(0).unwrap();
        assert_eq!(scan.ranges.len(), 180);
        // The ray straight ahead (angle 0) is in the middle of the scan.
        let ahead = scan
            .ranges
            .iter()
            .enumerate()
            .find(|(i, _)| close(scan.angle(*i), 0.0, 1e-9))
            .map(|(_, range)| *range)
            .unwrap();
        assert!(close(ahead, 1.0, 1e-9), "ahead: {ahead}");
        assert_eq!(sim.scan(1), None, "one lidar only");
    }

    #[test]
    fn a_lidar_sees_from_where_it_is_on_the_robot() {
        let mut world = World::empty(10.0, 4.0);
        world.start = Point::new(1.0, 2.0);
        world.start_yaw = PI; // facing the wall at x = 0
        let config = SimConfig {
            lidars: vec![LidarMount {
                config: crate::LidarConfig {
                    rays: 4, // behind, right, ahead, left (of the lidar)
                    ..crate::LidarConfig::default()
                },
                at: Point::new(0.2, 0.0), // 0.2 m in front of the wheels
                yaw: std::f64::consts::FRAC_PI_2, // its angle 0 to the left
                ..LidarMount::default()
            }],
            ..exact()
        };
        let mut sim = sim_in(world, config);
        let scan = sim.scan(0).unwrap();
        // The lidar is at x = 0.8; its "right" is the robot's front.
        assert!(close(scan.ranges[1], 0.8, 1e-9), "{:?}", scan.ranges);
        assert!(close(scan.ranges[3], 9.2, 1e-9) || scan.ranges[3] == f64::INFINITY);
    }

    #[test]
    fn a_distance_sensor_measures_the_closest_thing_in_its_cone() {
        let mut world = World::empty(10.0, 4.0);
        world.start = Point::new(1.0, 2.0);
        // Facing the wall at y = 4: 2 m ahead, 1 m to its left.
        world.start_yaw = PI / 2.0;
        let sensor = |yaw: f64| LidarMount {
            config: crate::LidarConfig {
                rays: 5,
                range_min: 0.02,
                range_max: 1.5,
                field_of_view: 15f64.to_radians(),
                ..crate::LidarConfig::default()
            },
            at: Point::new(0.1, 0.0),
            yaw,
            ..LidarMount::default()
        };
        let config = SimConfig {
            rangers: vec![sensor(0.0), sensor(PI / 2.0)],
            ..exact()
        };
        let mut sim = sim_in(world, config);
        // Ahead: 1.9 m, beyond its range.
        let ahead = sim.range(0).unwrap();
        assert_eq!(ahead.range, f64::INFINITY);
        assert_eq!((ahead.min_range, ahead.max_range), (0.02, 1.5));
        assert!(close(ahead.field_of_view, 15f64.to_radians(), 1e-12));
        // On the left, the wall at x = 0, 1 m away; the middle ray is the
        // closest.
        let left = sim.range(1).unwrap();
        assert!(close(left.range, 1.0, 1e-9), "{}", left.range);
        assert_eq!(sim.range(2), None);
    }

    #[test]
    fn an_imu_measures_the_turn_and_the_acceleration() {
        let mut sim = sim_in(World::empty(10.0, 10.0), exact());
        let still = sim.imu();
        assert_eq!(still.angular_velocity.z, 0.0);
        assert_eq!(still.linear_acceleration.x, 0.0);
        // Starting to drive: a step from 0 to 0.2 m/s.
        sim.set_command(Twist::drive(0.2, 0.5));
        sim.step(DT);
        let started = sim.imu();
        assert!(close(started.linear_acceleration.x, 0.2 / DT, 1e-9));
        drive(&mut sim, Twist::drive(0.2, 0.5), 1.0);
        let turning = sim.imu();
        assert!(close(turning.angular_velocity.z, 0.5, 1e-12));
        assert!(close(turning.linear_acceleration.x, 0.0, 1e-12));
        // Towards the inside of the turn: v × ω.
        assert!(close(turning.linear_acceleration.y, 0.1, 1e-12));
        assert!(close(turning.orientation.z, sim.pose().yaw(), 1e-12));
    }

    #[test]
    fn a_servo_turns_at_its_speed_and_carries_its_lidar() {
        use crate::{Frame3, Servo, Turning};
        use std::f64::consts::FRAC_PI_2;
        let mut world = World::empty(10.0, 4.0);
        world.start = Point::new(1.0, 2.0);
        world.start_yaw = PI; // facing the wall at x = 0
        // A turret in the robot's middle, turning around z at 60°/s, with
        // a lidar 0.2 m in front of its axis.
        let servos = Servos {
            servos: vec![Servo {
                name: "turret".to_owned(),
                start: 0.0,
                min: -FRAC_PI_2,
                max: FRAC_PI_2,
                speed: PI / 3.0,
            }],
            turnings: vec![Turning {
                servo: 0,
                point: [0.0; 3],
                axis: [0.0, 0.0, 1.0],
                start: 0.0,
            }],
        };
        let config = SimConfig {
            lidars: vec![LidarMount {
                config: crate::LidarConfig {
                    rays: 4, // behind, right, ahead, left (of the lidar)
                    ..crate::LidarConfig::default()
                },
                at: Point::new(0.2, 0.0),
                yaw: 0.0,
                moved_by: vec![0],
                frame: Frame3::standing([0.2, 0.0, 0.1], 0.0),
            }],
            servos,
            ..exact()
        };
        let mut sim = sim_in(world, config);
        // As built, it looks ahead: the wall is 0.8 m away.
        assert!(close(sim.scan(0).unwrap().ranges[2], 0.8, 1e-9));
        // Asked too far, it stops at the end of its travel.
        assert_eq!(sim.set_servo(0, 2.0), Some(FRAC_PI_2));
        assert_eq!(sim.set_servo(1, 0.0), None);
        // Half a second: 30 degrees.
        for _ in 0..25 {
            sim.step(DT);
        }
        assert!(close(sim.servo_angles()[0], PI / 6.0, 1e-9));
        for _ in 0..50 {
            sim.step(DT);
        }
        assert!(close(sim.servo_angles()[0], FRAC_PI_2, 1e-9));
        // Turned to the robot's left (the world's -y), 1.8 m from the wall
        // at y = 0; its right is the robot's front, 1 m from x = 0.
        let scan = sim.scan(0).unwrap();
        assert!(close(scan.ranges[2], 1.8, 1e-9), "{:?}", scan.ranges);
        assert!(close(scan.ranges[1], 1.0, 1e-9), "{:?}", scan.ranges);
        // A reset puts it back.
        sim.reset();
        assert_eq!(sim.servo_angles(), [0.0]);
    }

    #[test]
    fn start_must_be_free_and_inside() {
        let mut world = World::empty(4.0, 4.0);
        world.start = Point::new(0.1, 2.0);
        let err = Simulation::new(world.clone(), exact()).unwrap_err();
        assert_eq!(err.code(), "KD0805");
        world.start = Point::new(5.0, 2.0);
        let err = Simulation::new(world, exact()).unwrap_err();
        assert_eq!(err.code(), "KD0806");
    }
}
