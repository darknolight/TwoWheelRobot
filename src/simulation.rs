use std::f32::consts::{FRAC_PI_2, FRAC_PI_4, FRAC_PI_8};
use bevy::prelude::*;
use avian3d::{math::*, prelude::*};
use bevy_egui::{egui, EguiContexts, EguiPlugin, EguiPrimaryContextPass};

pub struct SimulationPlugin;

use crate::linear_system::LinearBalancingSystem;

#[derive(Component)]
struct VelocityMotorJoint;

#[derive(Resource)]
struct RobotController {
    // State
    target_theta: f32,
    sys: LinearBalancingSystem,
}

#[derive(Resource)]
struct InitialState {

}

impl Plugin for SimulationPlugin {
    fn build(&self, app: &mut App) {
        app
            .add_plugins((PhysicsPlugins::default(), EguiPlugin::default()))
            .add_systems(Startup, (create_robot, create_scene))
            .add_systems(FixedUpdate, (sensor_read, motor_control.after(sensor_read)))
            .add_systems(Update, (user_control))
            .add_systems(EguiPrimaryContextPass, controller_ui)
            // .add_systems(FixedUpdate, apply_physics)
            .insert_resource(Time::<Fixed>::from_hz(120.0));
    }
}

#[derive(Component)]
struct Robot;

#[derive(Component)]
struct BodyPivot;

#[derive(Component)]
struct Wheel {
    side_sign: f32
}

#[derive(Component)]
struct TargetVelocityText;
fn create_scene(
    mut commands: Commands,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
) {
    const GROUND_Y: f32 = -5.0;

    let ground_thickness = 0.5;

    let ground_mesh = meshes.add(Cuboid::new(
        40.0,
        ground_thickness,
        40.0,
    ));

    let ground_material = materials.add(
        StandardMaterial::from_color(Color::srgb(0.86,0.86,0.66)),
    );

    // The top surface is exactly at y = 0.
    commands.spawn((
        RigidBody::Static,
        Collider::cuboid(40.0, ground_thickness, 40.0),
        Friction::new(0.7),
        Mesh3d(ground_mesh),
        MeshMaterial3d(ground_material),
        Transform::from_xyz(
            0.0,
            GROUND_Y - ground_thickness / 2.0,
            0.0,
        ),
    ));

    commands.spawn((
        Text::new("target velocity: 0.00 rad/s"),
        TextFont {
            font_size: 24.0,
            ..default()
        },
        TextColor(Color::WHITE),
        Node {
            position_type: PositionType::Absolute,
            left: Val::Px(12.0),
            top: Val::Px(12.0),
            ..default()
        },
        TargetVelocityText,
    ));
}
fn create_robot(
    mut commands: Commands,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
) {

    let body_dimensions = Vec3::new(0.5, 1.5, 0.4);

    let wheel_radius = 0.16 * 3.0;
    let wheel_width = 0.2;

    let body_mesh = meshes.add(Cuboid::new(
        body_dimensions.x,
        body_dimensions.y,
        body_dimensions.z,
    ));

    let wheel_mesh = meshes.add(Cylinder::new(
        wheel_radius,
        wheel_width,
    ));

    let body_material =
        materials.add(StandardMaterial::from_color(Color::WHITE));

    let wheel_material =
        materials.add(StandardMaterial::from_color(Color::srgb(0.1, 0.1, 0.1)));

    // Wheel centers are outside the body along X.
    let wheel_x = body_dimensions.x / 2.0 + wheel_width / 2.0;

    // Put the wheels on the ground.
    let wheel_y = wheel_radius;

    // Put the body center above the wheel axle.
    // This makes the bottom of the body line up with the wheel centers.
    let body_center = Vec3::new(
        0.0,
        wheel_y + body_dimensions.y / 2.0,
        0.0,
    );

    let left_wheel_center = Vec3::new(-wheel_x, wheel_y, 0.0);
    let right_wheel_center = Vec3::new(wheel_x, wheel_y, 0.0);

    // Cylinder local Y axis becomes world X, so the wheel axle points left/right.
    let wheel_rotation = Quat::from_rotation_z(-FRAC_PI_2);

    let cog_distance = body_dimensions.y * 0.5;
    let motor_damping = 0.8;

    let body = commands
        .spawn((
            Robot,
            Mesh3d(body_mesh),
            MeshMaterial3d(body_material),
            Transform::from_translation(body_center),
            RigidBody::Dynamic,
            Collider::cuboid(
                body_dimensions.x,
                body_dimensions.y,
                body_dimensions.z,
            ),
            SleepingDisabled,
        ))
        .id();

    let left_wheel = commands
        .spawn((
            Wheel { side_sign: 1.0 },
            Mesh3d(wheel_mesh.clone()),
            MeshMaterial3d(wheel_material.clone()),
            Transform {
                translation: left_wheel_center,
                rotation: wheel_rotation,
                ..default()
            },
            RigidBody::Dynamic,
            Collider::cylinder(wheel_radius, wheel_width),
            SleepingDisabled,
        ))
        .id();

    let right_wheel = commands
        .spawn((
            Wheel { side_sign: -1.0 },
            Mesh3d(wheel_mesh),
            MeshMaterial3d(wheel_material),
            Transform {
                translation: right_wheel_center,
                rotation: wheel_rotation,
                ..default()
            },
            RigidBody::Dynamic,
            Collider::cylinder(wheel_radius, wheel_width),
            SleepingDisabled,
        ))
        .id();

    commands.spawn((
        RevoluteJoint::new(body, left_wheel)
            .with_anchor(left_wheel_center)
            .with_basis(Quat::IDENTITY)
            .with_hinge_axis(Vector::X)
            .with_motor(AngularMotor {
                target_velocity: 0.0,
                max_torque: 1000.0,
                motor_model: MotorModel::AccelerationBased {
                    stiffness: 0.1,
                    damping: motor_damping,
                },
                ..default()
            })
                   ,
        JointCollisionDisabled,
        VelocityMotorJoint,
    ));

    commands.spawn((
        RevoluteJoint::new(body, right_wheel)
            .with_anchor(right_wheel_center)
            .with_basis(Quat::IDENTITY)
            .with_hinge_axis(Vector::X)
            .with_motor(AngularMotor {
                target_velocity: 0.0,
                max_torque: 1000.0,
                motor_model: MotorModel::AccelerationBased {
                    stiffness: 0.1,
                    damping: motor_damping,
                },
                ..default()
            })
            ,
        JointCollisionDisabled,
        VelocityMotorJoint,
    ));

    let body_volume = body_dimensions.x * body_dimensions.y * body_dimensions.z;
    let wheel_volume = PI * wheel_radius * wheel_radius * wheel_width;

    let wheel_volume_ratio = wheel_volume / body_volume;

    let body_mass = 1.0;

    let wheel_mass = wheel_volume_ratio * body_mass;

    let wheel_inertia = 0.5 * wheel_mass * wheel_radius * wheel_radius;

    commands.insert_resource(RobotController {
        sys: LinearBalancingSystem{
            length: cog_distance,
            radius: wheel_radius,
            body_mass: body_mass,
            wheel_mass: wheel_mass,
            wheel_inertia: wheel_inertia,
            motor_damping: 1.0,
            ..Default::default()
        },
        target_theta: 0.0,
    });
}

fn user_control(
    keyboard: Res<ButtonInput<KeyCode>>,
    mut system: ResMut<RobotController>
) {
    if keyboard.pressed(KeyCode::KeyW) {
        system.target_theta = 0.17;
    }
    else if keyboard.pressed(KeyCode::KeyS) {
        system.target_theta = -0.17;
    } else {
        system.target_theta =
            if system.sys.theta > 0.0 {
                -0.01
            } else {
                0.01
            };
    }
}



fn sensor_read(
    mut controller: ResMut<RobotController>,

    body: Single<
        (&Transform, &AngularVelocity),
        With<Robot>,
    >,

    wheels: Query<
        (&Transform, &AngularVelocity),
        With<Wheel>,
    >,
    mut text: Single<&mut Text, With<TargetVelocityText>>,
    time: Res<Time<Fixed>>,
) {
    let (body_transform, body_angular_velocity) = *body;

    // Body tilt angle around X.
    let (theta, _, _) = body_transform.rotation.to_euler(EulerRot::XYZ);

    // Body tilt angular velocity.
    let d_theta = body_angular_velocity.x;

    let mut d_phi_sum = 0.0;
    let mut wheel_count = 0.0;

    for (wheel_transform, wheel_angular_velocity) in &wheels {
        /*
         * The wheel cylinder's local Y axis is the axle.
         * Because you rotated the wheel mesh by -FRAC_PI_2 around Z,
         * local Y points along the world X axle.
         *
         * This dot product gives angular velocity around the wheel axle.
         */
        let axle_world = wheel_transform.rotation * Vec3::Y;

        let wheel_spin = wheel_angular_velocity.0.dot(axle_world);

        d_phi_sum += wheel_spin;
        wheel_count += 1.0;
    }

    if wheel_count == 0.0 {
        return;
    }

    let d_phi = d_phi_sum / wheel_count;

    controller.sys.theta = theta;
    controller.sys.phi += d_phi * time.delta_secs();
    controller.sys.d_theta = d_theta;
    controller.sys.d_phi = d_phi;
}

fn controller_ui(
    mut contexts: EguiContexts,
    mut controller: ResMut<RobotController>,

    mut body: Single<
        (
            &mut Transform,
            &mut Position,
            &mut Rotation,
            &mut LinearVelocity,
            &mut AngularVelocity,
        ),
        With<Robot>,
    >,

    mut wheels: Query<
        (
            &Wheel,
            &mut Transform,
            &mut Position,
            &mut Rotation,
            &mut LinearVelocity,
            &mut AngularVelocity,
        ),
    >,

    mut joints: Query<&mut RevoluteJoint, With<VelocityMotorJoint>>,
) -> Result {
    let mut reset_clicked = false;

    egui::Window::new("Controller Gains").show(contexts.ctx_mut()?, |ui| {
        ui.label("State feedback gains");

        ui.add(egui::Slider::new(&mut controller.sys.gain.x, -100.0..=100.0).text("k_phi"));
        ui.add(egui::Slider::new(&mut controller.sys.gain.y, -200.0..=200.0).text("k_theta"));
        ui.add(egui::Slider::new(&mut controller.sys.gain.z, -50.0..=50.0).text("k_d_phi"));
        ui.add(egui::Slider::new(&mut controller.sys.gain.w, -50.0..=50.0).text("k_d_theta"));

        ui.separator();

        if ui.button("Reset").clicked() {
            reset_clicked = true;
        }
    });

    if reset_clicked {
        // Reset gains.
        controller.sys.gain.x = 0.0;
        controller.sys.gain.y = 0.0;
        controller.sys.gain.z = 0.0;
        controller.sys.gain.w = 0.0;

        // Reset controller state.
        controller.target_theta = 0.0;
        controller.sys.phi = 0.0;
        controller.sys.theta = 0.0;
        controller.sys.d_phi = 0.0;
        controller.sys.d_theta = 0.0;

        // Same dimensions used in create_robot().
        let body_dimensions = Vec3::new(0.5, 1.5, 0.4);
        let wheel_radius = 0.16 * 3.0;
        let wheel_width = 0.2;

        let wheel_x = body_dimensions.x / 2.0 + wheel_width / 2.0;
        let wheel_y = wheel_radius;

        let body_center = Vec3::new(
            0.0,
            wheel_y + body_dimensions.y / 2.0,
            0.0,
        );

        let wheel_rotation = Quat::from_rotation_z(-FRAC_PI_2);

        // Reset body.
        {
            let (
                mut transform,
                mut position,
                mut rotation,
                mut linear_velocity,
                mut angular_velocity,
            ) = body.into_inner();

            transform.translation = body_center;
            transform.rotation = Quat::IDENTITY;

            position.0 = body_center;
            rotation.0 = Quat::IDENTITY;

            linear_velocity.0 = Vec3::ZERO;
            angular_velocity.0 = Vec3::ZERO;
        }

        // Reset wheels.
        for (
            wheel,
            mut transform,
            mut position,
            mut rotation,
            mut linear_velocity,
            mut angular_velocity,
        ) in &mut wheels {
            let wheel_center = Vec3::new(
                -wheel.side_sign * wheel_x,
                wheel_y,
                0.0,
            );

            transform.translation = wheel_center;
            transform.rotation = wheel_rotation;

            position.0 = wheel_center;
            rotation.0 = wheel_rotation;

            linear_velocity.0 = Vec3::ZERO;
            angular_velocity.0 = Vec3::ZERO;
        }

        // Stop motors.
        for mut joint in &mut joints {
            joint.motor.enabled = false;
            joint.motor.target_velocity = 0.0;
            joint.motor.max_torque = 0.0;
        }
    }

    Ok(())
}

fn motor_control(
    mut controller: ResMut<RobotController>,
    mut joints: Query<&mut RevoluteJoint, With<VelocityMotorJoint>>,
    mut text: Single<&mut Text, With<TargetVelocityText>>,
    time: Res<Time<Fixed>>,
) {
    let feedback = -controller.sys.run_feedback(time.delta_secs());

    let target_velocity = feedback.signum() * 2.0;
    for mut joint in &mut joints {
        joint.motor.enabled = true;
        joint.motor.target_velocity = feedback;
        joint.motor.max_torque = 2.0;
    }
}