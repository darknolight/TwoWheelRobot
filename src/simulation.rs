use std::f32::consts::{FRAC_PI_2, FRAC_PI_4, FRAC_PI_8};
use bevy::prelude::*;
use avian3d::{math::*, prelude::*};
use bevy::image::ImageLoaderSettings;
use bevy_egui::{egui, EguiContexts, EguiPlugin, EguiPrimaryContextPass};
use nalgebra::RowVector4;

pub struct SimulationPlugin;

use crate::linear_system::LinearBalancingSystem;

#[derive(Component)]
struct VelocityMotorJoint;

#[derive(Resource)]
struct RobotController {
    // State
    target_theta: f32,
    sys: LinearBalancingSystem,
    reset_requested: bool,
}

#[derive(Resource)]
struct InitialState {

}

impl Plugin for SimulationPlugin {
    fn build(&self, app: &mut App) {
        app
            .add_plugins((PhysicsPlugins::default(), EguiPlugin::default()))
            .add_systems(Startup, (create_robot, create_scene))
            .add_systems(FixedUpdate, (reset_robot, sensor_read.after(reset_robot), motor_control.after(sensor_read)))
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
    mut asset_server: ResMut<AssetServer>,
) {
    const GROUND_Y: f32 = -5.0;

    let ground_thickness = 0.5;

    let ground_mesh = meshes.add(Cuboid::new(
        40.0,
        ground_thickness,
        40.0,
    ));


    // let ground_texture = asset_server.load("textures/rock_terrain.png");
    // let normal_texture: Handle<Image> =
    //     asset_server.load_with_settings(
    //         "normals/rock_terrain.png",
    //         |settings: &mut ImageLoaderSettings| {
    //             settings.is_srgb = false;
    //         },
    //     );

    let ground_material = materials.add(
        StandardMaterial::from_color(Color::srgb(0.9, 0.9, 0.9))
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
    let controller = spawn_robot(&mut commands, &mut meshes, &mut materials);
    commands.insert_resource(controller);
}

fn spawn_robot(
    commands: &mut Commands,
    meshes: &mut Assets<Mesh>,
    materials: &mut Assets<StandardMaterial>,
) -> RobotController {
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
        materials.add(StandardMaterial::from_color(Color::srgb(0.0, 0.0, 0.0)));

    let wheel_x = body_dimensions.x / 2.0 + wheel_width / 2.0;
    let wheel_y = wheel_radius;

    let body_center = Vec3::new(
        0.0,
        wheel_y + body_dimensions.y / 2.0,
        0.0,
    );

    let left_wheel_center = Vec3::new(-wheel_x, wheel_y, 0.0);
    let right_wheel_center = Vec3::new(wheel_x, wheel_y, 0.0);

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
            }),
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
            }),
        JointCollisionDisabled,
        VelocityMotorJoint,
    ));

    let body_volume = body_dimensions.x * body_dimensions.y * body_dimensions.z;
    let wheel_volume = PI * wheel_radius * wheel_radius * wheel_width;

    let wheel_volume_ratio = wheel_volume / body_volume;

    let body_mass = 1.0;
    let wheel_mass = wheel_volume_ratio * body_mass;
    let wheel_inertia = 0.5 * wheel_mass * wheel_radius * wheel_radius;
    let body_inertia = 0.5 * body_mass * cog_distance * cog_distance;

    let mut sys = LinearBalancingSystem {
        length: cog_distance,
        radius: wheel_radius,
        body_mass,
        wheel_mass,
        wheel_inertia,
        body_inertia,
        motor_damping,
        ..Default::default()
    };

    println!("{:#?}", sys);

    // sys.gain.x = 0.0;
    // sys.gain.y = 0.0;
    // sys.gain.z = 0.0;
    // sys.gain.w = 0.0;

    sys.gain = RowVector4::<f32>::new(0.0, 4.0, 0.0, 0.0);

    RobotController {
        sys,
        target_theta: 0.0,
        reset_requested: false,
    }
}

fn user_control(
    keyboard: Res<ButtonInput<KeyCode>>,
    mut system: ResMut<RobotController>,
    mut robot: Single<&mut Transform, With<Robot>>,
) {
    if keyboard.pressed(KeyCode::Space) {
        system.sys.theta = FRAC_PI_8;
        robot.rotate_x(FRAC_PI_8);
    }
    if keyboard.pressed(KeyCode::KeyW) {
        system.target_theta = FRAC_PI_4;
    }
    else if keyboard.pressed(KeyCode::KeyS) {
        system.target_theta = -FRAC_PI_4;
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
) -> Result {
    egui::Window::new("SETTINGS").show(contexts.ctx_mut()?, |ui| {
        ui.label("Feedback Gains");

        ui.add(egui::Slider::new(&mut controller.sys.gain.x, -100.0..=100.0).text("k_phi"));
        ui.add(egui::Slider::new(&mut controller.sys.gain.y, -200.0..=200.0).text("k_theta"));
        ui.add(egui::Slider::new(&mut controller.sys.gain.z, -50.0..=50.0).text("k_d_phi"));
        ui.add(egui::Slider::new(&mut controller.sys.gain.w, -50.0..=50.0).text("k_d_theta"));

        ui.separator();

        if ui.button("Reset").clicked() {
            controller.reset_requested = true;
        }
    });

    Ok(())
}

fn reset_robot(
    mut commands: Commands,
    mut controller: ResMut<RobotController>,

    robot_entities: Query<
        Entity,
        Or<(
            With<Robot>,
            With<Wheel>,
            With<VelocityMotorJoint>,
        )>,
    >,

    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
) {
    if !controller.reset_requested {
        return;
    }

    for entity in &robot_entities {
        commands.entity(entity).despawn();
    }

    let new_controller = spawn_robot(&mut commands, &mut meshes, &mut materials);
    *controller = new_controller;
}

fn motor_control(
    mut controller: ResMut<RobotController>,
    mut joints: Query<&mut RevoluteJoint, With<VelocityMotorJoint>>,
    mut text: Single<&mut Text, With<TargetVelocityText>>,
    time: Res<Time<Fixed>>,
) {
    let target_theta = controller.target_theta;
    let feedback = -controller.sys.run_feedback(time.delta_secs(), target_theta);

    text.0 = controller.sys.d_phi.to_string();

    let target_velocity = feedback.signum() * 2.0;
    for mut joint in &mut joints {
        joint.motor.enabled = true;
        joint.motor.target_velocity = feedback;
        joint.motor.max_torque = controller.sys.motor_gain;
    }
}