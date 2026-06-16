// use std::f32::consts::FRAC_PI_2;
// use bevy::prelude::*;
// use avian3d::{math::*, prelude::*};
// pub struct RobotPlugin;
//
// use crate::linear_system::LinearBalancingSystem;
//
// #[derive(Component)]
// struct VelocityMotorJoint;
//
// #[derive(Resource)]
// struct RobotController {
//     // State
//     sys: LinearBalancingSystem,
// }
//
// impl Plugin for RobotPlugin {
//     fn build(&self, app: &mut App) {
//         app
//             .add_plugins(PhysicsPlugins::default())
//             .add_systems(Startup, (create_robot, create_scene))
//             .add_systems(Update, user_input)
//             // .add_systems(FixedUpdate, apply_physics)
//             .insert_resource(Time::<Fixed>::from_hz(120.0));
//     }
// }
//
// #[derive(Component)]
// struct Robot;
//
// #[derive(Component)]
// struct BodyPivot;
//
// #[derive(Component)]
// struct Wheel;
//
// fn create_scene(
//     mut commands: Commands,
//     mut meshes: ResMut<Assets<Mesh>>,
//     mut materials: ResMut<Assets<StandardMaterial>>,
// ) {
//     const GROUND_Y: f32 = -5.0;
//
//     let ground_thickness = 0.5;
//
//     let ground_mesh = meshes.add(Cuboid::new(
//         40.0,
//         ground_thickness,
//         40.0,
//     ));
//
//     let ground_material = materials.add(
//         StandardMaterial::from_color(Color::srgb(0.25, 0.3, 0.25)),
//     );
//
//     // The top surface is exactly at y = 0.
//     commands.spawn((
//         RigidBody::Static,
//         Collider::cuboid(40.0, ground_thickness, 40.0),
//         Friction::new(1.0),
//         Mesh3d(ground_mesh),
//         MeshMaterial3d(ground_material),
//         Transform::from_xyz(
//             0.0,
//             GROUND_Y - ground_thickness / 2.0,
//             0.0,
//         ),
//     ));
// }
// fn create_robot(
//     mut commands: Commands,
//     mut meshes: ResMut<Assets<Mesh>>,
//     mut materials: ResMut<Assets<StandardMaterial>>,
// ) {
//
//     let body_dimensions = Vec3::new(1.0, 1.5, 0.6);
//
//     let wheel_radius = 0.5;
//     let wheel_width = 0.3;
//
//     let body_mesh = meshes.add(Cuboid::new(
//         body_dimensions.x,
//         body_dimensions.y,
//         body_dimensions.z,
//     ));
//
//     let wheel_mesh = meshes.add(Cylinder::new(
//         wheel_radius,
//         wheel_width,
//     ));
//
//     let body_material =
//         materials.add(StandardMaterial::from_color(Color::WHITE));
//
//     let wheel_material =
//         materials.add(StandardMaterial::from_color(Color::srgb(0.1, 0.1, 0.1)));
//
//     // Wheel centers are outside the body along X.
//     let wheel_x = body_dimensions.x / 2.0 + wheel_width / 2.0;
//
//     // Put the wheels on the ground.
//     let wheel_y = wheel_radius;
//
//     // Put the body center above the wheel axle.
//     // This makes the bottom of the body line up with the wheel centers.
//     let body_center = Vec3::new(
//         0.0,
//         wheel_y + body_dimensions.y / 2.0,
//         0.0,
//     );
//
//     let left_wheel_center = Vec3::new(-wheel_x, wheel_y, 0.0);
//     let right_wheel_center = Vec3::new(wheel_x, wheel_y, 0.0);
//
//     // Cylinder local Y axis becomes world X, so the wheel axle points left/right.
//     let wheel_rotation = Quat::from_rotation_z(-FRAC_PI_2);
//
//     let body = commands
//         .spawn((
//             Robot,
//             Mesh3d(body_mesh),
//             MeshMaterial3d(body_material),
//             Transform::from_translation(body_center),
//             RigidBody::Dynamic,
//             Collider::cuboid(
//                 body_dimensions.x,
//                 body_dimensions.y,
//                 body_dimensions.z,
//             ),
//             SleepingDisabled,
//         ))
//         .id();
//
//     let left_wheel = commands
//         .spawn((
//             Wheel,
//             Mesh3d(wheel_mesh.clone()),
//             MeshMaterial3d(wheel_material.clone()),
//             Transform {
//                 translation: left_wheel_center,
//                 rotation: wheel_rotation,
//                 ..default()
//             },
//             RigidBody::Dynamic,
//             Collider::cylinder(wheel_radius, wheel_width),
//             SleepingDisabled,
//         ))
//         .id();
//
//     let right_wheel = commands
//         .spawn((
//             Wheel,
//             Mesh3d(wheel_mesh),
//             MeshMaterial3d(wheel_material),
//             Transform {
//                 translation: right_wheel_center,
//                 rotation: wheel_rotation,
//                 ..default()
//             },
//             RigidBody::Dynamic,
//             Collider::cylinder(wheel_radius, wheel_width),
//             SleepingDisabled,
//         ))
//         .id();
//
//     commands.spawn((
//         RevoluteJoint::new(body, left_wheel)
//             .with_anchor(left_wheel_center)
//             .with_basis(Quat::IDENTITY)
//             .with_hinge_axis(Vector::X)
//             .with_motor(AngularMotor {
//                 target_velocity: 0.0,
//                 max_torque: 1000.0,
//                 motor_model: MotorModel::AccelerationBased {
//                     stiffness: 0.0,
//                     damping: 1.0,
//                 },
//                 ..default()
//             }),
//         JointCollisionDisabled,
//         VelocityMotorJoint,
//     ));
//
//     commands.spawn((
//         RevoluteJoint::new(body, right_wheel)
//             .with_anchor(right_wheel_center)
//             .with_basis(Quat::IDENTITY)
//             .with_hinge_axis(Vector::X)
//             .with_motor(AngularMotor {
//                 target_velocity: 0.0,
//                 max_torque: 1000.0,
//                 motor_model: MotorModel::AccelerationBased {
//                     stiffness: 0.0,
//                     damping: 1.0,
//                 },
//                 ..default()
//             }),
//         JointCollisionDisabled,
//         VelocityMotorJoint,
//     ));
//
//     commands.insert_resource(RobotController {
//         sys: LinearBalancingSystem{
//             length: body_dimensions.y / 2.0,
//                 ..Default::default()
//         }
//     });
// }
//
// fn user_input(
//     time: Res<Time>,
//     keyboard: Res<ButtonInput<KeyCode>>,
//     mut robot_controller: ResMut<RobotController>,
// ) {
//     if keyboard.just_pressed(KeyCode::Space) {
//         robot_controller.sys.theta += FRAC_PI_2 * 0.05;
//     }
// }
//
// // fn update_model(
// //     mut body: Single<
// //         &mut Transform,
// //         (With<BodyPivot>, Without<Robot>, Without<Wheel>),
// //     >,
// //
// //     mut wheels: Query<
// //         &mut Transform,
// //         (With<Wheel>, Without<Robot>, Without<BodyPivot>),
// //     >,
// //
// // ) {
// //     // The robot moves along Bevy's Z axis.
// //     robot.translation.z = sys.x;
// //
// //     // Body tilt is rotation about the wheel axle.
// //     body.rotation = Quat::from_rotation_x(sys.theta);
// //
// //     // Absolute wheel rotation. Both wheels roll together.
// //     let wheel_rotation =
// //         Quat::from_rotation_z(-FRAC_PI_2)
// //             * Quat::from_rotation_y(sys.phi);
// //
// //     for mut wheel in &mut wheels {
// //         wheel.rotation = wheel_rotation;
// //     }
// // }
// //
// // fn apply_physics(
// //     mut controller: ResMut<RobotController>,
// //     time: Res<Time<Fixed>>,
// //
// //     mut robot: Single<
// //         &mut Transform,
// //         (With<Robot>, Without<BodyPivot>, Without<Wheel>),
// //     >,
// //
// //     mut body: Single<
// //         &mut Transform,
// //         (With<BodyPivot>, Without<Robot>, Without<Wheel>),
// //     >,
// //
// //     mut wheels: Query<
// //         &mut Transform,
// //         (With<Wheel>, Without<Robot>, Without<BodyPivot>),
// //     >,
// // ) {
// //     let dt = time.delta_secs();
// //     let sys = &mut controller.sys;
// //
// //     let r = sys.radius;
// //     let l = sys.length;
// //     let mb = sys.body_mass;
// //     let mw = sys.wheel_mass;
// //     let ib = sys.body_inertia;
// //     let iw = sys.wheel_inertia;
// //
// //     if r <= 0.0
// //         || l <= 0.0
// //         || sys.motor_resistance <= 0.0
// //     {
// //         return;
// //     }
// //
// //     let theta = sys.theta;
// //     let d_phi = sys.d_phi;
// //     let d_theta = sys.d_theta;
// //
// //     let sin_theta = theta.sin();
// //     let cos_theta = theta.cos();
// //
// //     /*
// //      * Motor/gearbox quantities reflected to the wheel shaft.
// //      *
// //      * phi_w = phi - theta
// //      */
// //     let n_squared = sys.n * sys.n;
// //
// //     let drive_inertia =
// //         sys.rotor_inertia * n_squared
// //             + sys.gearbox_inertia;
// //
// //     let electrical_damping =
// //         sys.k * sys.k / sys.motor_resistance;
// //
// //     let drive_damping =
// //         (sys.motor_damping + electrical_damping)
// //             * n_squared
// //             + sys.gearbox_damping;
// //
// //     // Equivalent motor torque term K*n/R * voltage.
// //     let motor_input =
// //         sys.k * sys.n / sys.motor_resistance
// //             * sys.voltage;
// //
// //     /*
// //      * Nonlinear mass matrix:
// //      *
// //      * [e11 e12] [dd_phi  ] = [rhs1]
// //      * [e21 e22] [dd_theta]   [rhs2]
// //      */
// //     let e11 =
// //         mb * r * r / 2.0
// //             + mw * r * r
// //             + iw
// //             + drive_inertia;
// //
// //     let e12 =
// //         mb * r * l * cos_theta / 2.0
// //             - drive_inertia;
// //
// //     let e21 = e12;
// //
// //     let e22 =
// //         (mb * l * l + ib) / 2.0
// //             + drive_inertia;
// //
// //     /*
// //      * The theta-dot-squared term is the nonlinear inertial
// //      * coupling. The sin(theta) term is gravity.
// //      */
// //     let rhs1 =
// //         motor_input
// //             - (sys.wheel_damping + drive_damping) * d_phi
// //             + drive_damping * d_theta
// //             + mb * r * l * sin_theta
// //             * d_theta * d_theta
// //             / 2.0;
// //
// //     let rhs2 =
// //         -motor_input
// //             + drive_damping * d_phi
// //             - drive_damping * d_theta
// //             + mb * sys.g * l * sin_theta / 2.0;
// //
// //     let determinant = e11 * e22 - e12 * e21;
// //
// //     if determinant.abs() < 1.0e-8 {
// //         return;
// //     }
// //
// //     sys.dd_phi =
// //         (rhs1 * e22 - e12 * rhs2)
// //             / determinant;
// //
// //     sys.dd_theta =
// //         (e11 * rhs2 - e21 * rhs1)
// //             / determinant;
// //
// //
// //     // Semi-implicit Euler integration.
// //     sys.d_phi += sys.dd_phi * dt;
// //     sys.d_theta += sys.dd_theta * dt;
// //
// //     sys.phi += sys.d_phi * dt;
// //     sys.theta += sys.d_theta * dt;
// //
// //     // No-slip wheel constraint.
// //     sys.x = r * sys.phi;
// //
// //     /*
// //      * Torque at one gearbox output shaft. Both motors are
// //      * assumed to receive the same voltage.
// //      */
// //     sys.t_w =
// //         motor_input
// //             - drive_inertia
// //             * (sys.dd_phi - sys.dd_theta)
// //             - drive_damping
// //             * (sys.d_phi - sys.d_theta);
// //
// //     sys.trq_l = sys.t_w;
// //     sys.trq_r = sys.t_w;
// //
// //     // The robot moves along Bevy's Z axis.
// //     robot.translation.z = sys.x;
// //
// //     // Body tilt is rotation about the wheel axle.
// //     body.rotation = Quat::from_rotation_x(sys.theta);
// //
// //     // Absolute wheel rotation. Both wheels roll together.
// //     let wheel_rotation =
// //         Quat::from_rotation_z(-FRAC_PI_2)
// //             * Quat::from_rotation_y(sys.phi);
// //
// //     for mut wheel in &mut wheels {
// //         wheel.rotation = wheel_rotation;
// //     }
// //
// //     let theta_reference = if sys.theta < 0.0 {
// //         0.01
// //     } else if sys.theta > 0.0 {
// //         -0.01
// //     } else {
// //         0.0
// //     };
// //
// //     let kp = 64.0;
// //     let kd: f32 = 14.4;
// //     let max_voltage: f32 = 12.0;
// //
// //     sys.step(dt, theta_reference, kp, kd, max_voltage).expect("Controller Failed");
// //
// // }
