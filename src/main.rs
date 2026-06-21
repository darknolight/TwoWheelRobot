mod controller;
mod linear_system;
mod simulation;

use bevy::prelude::*;

use bevy::camera_controller::free_camera::{FreeCamera, FreeCameraPlugin};
use crate::simulation::SimulationPlugin;

fn main() {
    App::new()
        .add_plugins((DefaultPlugins.set(
            WindowPlugin {
                primary_window: Some(Window{
                    title: "Robot Simulation".to_string(),
                    ..Default::default()
                }),
                ..Default::default()
            }
        ),
        SimulationPlugin,
        FreeCameraPlugin,
        ))
        .add_systems(Startup, setup_scene)
        .run();
}

fn setup_scene(
    mut commands: Commands,
) {
    commands.spawn((
        Camera3d::default(),
        Camera {
            clear_color: ClearColorConfig::Custom(Color::BLACK),
            ..default()
        },
        Transform::from_translation(Vec3::new(14.0, -1.0, 0.0)).looking_at(Vec3::new(0.0, -5.0, 0.0), Vec3::Y),
    ));

    // light
    commands.spawn((
        DirectionalLight {
            illuminance: 15_000.0,
            shadows_enabled: true,
            ..default()
        },
        Transform::from_rotation(
            Quat::from_euler(
                EulerRot::XYZ,
                -std::f32::consts::FRAC_PI_4,
                -std::f32::consts::FRAC_PI_4,
                0.0,
            )
        ),
    ));
}
