use nalgebra::*;


pub struct LinearBalancingSystem {
    pub phi: f32, // wheel rotation angle
    pub theta: f32, // body tilt angle
    pub d_phi: f32,
    pub d_theta: f32,
    pub dd_phi: f32,
    pub dd_theta: f32,
    pub x: f32, // horizontal position
    pub voltage: f32, // motor armature voltage
    pub trq_r: f32, // Right wheel torque
    pub trq_l: f32, // Left wheel torque
    pub t_w: f32, //
    pub body_mass: f32, // Mass of Body
    pub wheel_mass: f32, // Mass of One Wheel
    pub body_inertia: f32, // Moment of Inertia of Body
    pub wheel_inertia: f32, // Moment of Inertia of One Wheel
    pub rotor_inertia: f32, // Moment of Inertia of motor rotor
    pub gearbox_inertia: f32, // Moment of Inertia of gearbox
    pub motor_damping: f32, // Damping Constant for Motor
    pub wheel_damping: f32, // Damping Constant of Wheel (From rolling friction)
    pub gearbox_damping: f32, // Damping Constant of gearbox (From internal friction)
    pub n: f32, // gearbox ratio
    pub radius: f32, // wheel radius
    pub length: f32, // distance from axle to center of mass
    pub motor_resistance: f32, // motor electrical resistance
    pub k: f32, // motor torque constant
    pub g: f32, // Vertical acceleration (gravity)

    pub gain : RowVector4<f32>,
    pub setup: bool, // K matrix
}

impl Default for LinearBalancingSystem {
    fn default() -> Self {
        Self {
            phi: 0.0,
            theta: 0.0,
            d_phi: 0.001,
            d_theta: 0.0,
            dd_phi: 0.0,
            dd_theta: 0.0,

            x: 0.0,
            voltage: 0.0,

            trq_r: 0.0,
            trq_l: 0.0,
            t_w: 0.0,

            body_mass: 1.0,
            wheel_mass: 0.1,

            body_inertia: 0.01,
            wheel_inertia: 0.001,
            rotor_inertia: 0.0001,
            gearbox_inertia: 0.0001,

            motor_damping: 1.0,
            wheel_damping: 0.1,
            gearbox_damping: 0.0,

            n: 1.0,
            radius: 0.05,
            length: 0.25,

            motor_resistance: 1.0,
            k: 0.1,

            g: 9.81,

            gain: RowVector4::<f32>::new(15.0, 40.0, 0.0, 1.0),
            setup: false,
        }
    }
}


impl LinearBalancingSystem {
    fn calculate_inertia_matrix(&self) -> Matrix2<f32> {
        let mb = self.body_mass;
        let mw = self.wheel_mass;
        let r = self.radius;
        let l = self.length;

        let ib = self.body_inertia;
        let iw = self.wheel_inertia;
        let im = self.rotor_inertia;
        let ig = self.gearbox_inertia;

        let n2 = self.n * self.n;

        Matrix2::new(
            // E11
            mb * r * r / 2.0
                + mw * r * r
                + iw
                + im * n2
                + ig,

            // E12
            mb * r * l / 2.0
                - im * n2
                - ig,

            // E21
            mb * r * l / 2.0
                - im * n2
                - ig,

            // E22
            mb * l * l / 2.0
                + ib / 2.0
                + im * n2
                + ig,
        )
    }

    fn calculate_damping_matrix(&self) -> Matrix2<f32> {
        let n2 = self.n * self.n;

        // Motor damping reflected through the gearbox.
        let motor_damping = self.motor_damping * n2;

        // Electrical damping caused by motor back-EMF.
        let electrical_damping =
            self.k * self.k * n2 / self.motor_resistance;

        let relative_damping =
            motor_damping
                + electrical_damping
                + self.gearbox_damping;

        Matrix2::new(
            self.wheel_damping + relative_damping,
            -relative_damping,
            -relative_damping,
            relative_damping,
        )
    }

    fn calculate_position_matrix(&self) -> Matrix2<f32> {
        Matrix2::new(
            0.0,
            0.0,
            0.0,

            // Negative because the upright inverted pendulum
            // is destabilized by gravity.
            -self.body_mass * self.g * self.length / 2.0,
        )
    }

    fn calculate_input_vector(&self) -> Vector2<f32> {
        let motor_gain =
            self.k * self.n / self.motor_resistance;

        Vector2::new(
            motor_gain,
            -motor_gain,
        )
    }

    pub fn run_feedback(&mut self, dt: f32) -> f32 {
        let q = Vector4::new(self.phi, self.theta, self.d_phi, self.d_theta);
        let x = self.state(q, self.voltage, dt);

        let r = 0.0;
        let K = Matrix1x4::new(self.gain.x, self.gain.y, self.gain.z, self.gain.w);
        let u = r - (K * x)[0];

        self.voltage = u;
        u
    }

    pub fn state(&mut self, q: Vector4<f32>, vs: f32, dt: f32) -> Vector4<f32> {

        let phi = q.x;
        let theta = q.y;
        let d_phi = q.z;
        let d_theta = q.w;

        let E = self.calculate_inertia_matrix();
        let F = self.calculate_damping_matrix();
        let G = self.calculate_position_matrix();
        let H = self.calculate_input_vector();

        let inv = E.try_inverse().unwrap();

        let mg = -inv * G;
        let mf = -inv * F;
        let mh = -inv * H;

        let state_matrix = Matrix4::new(
            0.0, 0.0, 1.0, 0.0,
            0.0, 0.0, 0.0, 1.0,
            mg.m11, mg.m12, mf.m11, mf.m12,
            mg.m21, mg.m22, mf.m21, mf.m22,
        );

        let u_matrix = Vector4::new(0.0, 0.0, mh.x, mh.y);

        let dx = state_matrix * Vector4::new(phi, theta, d_phi, d_theta) + u_matrix * vs;

        let x = q + dx * dt;


        // if !self.setup {
        //     self.gain
        //
        //     self.setup = true;
        // }



        let C = Matrix2x4::new(
            self.radius, 0.0, 0.0, 0.0,
            0.0, 1.0, 0.0, 0.0
        );
        let y = C * x;


        x
    }
}

// pub fn step(&self, q: Vector4<f32>, vs: f32, dt: f32) -> Vector2<f32> {
//
//     let phi = q.x;
//     let theta = q.y;
//     let d_phi = q.z;
//     let d_theta = q.w;
//
//     let E = self.calculate_inertia_matrix();
//     let F = self.calculate_damping_matrix();
//     let G = self.calculate_position_matrix();
//     let H = self.calculate_input_vector();
//
//     let inv = E.try_inverse().unwrap();
//
//     let mg = -inv * G;
//     let mf = -inv * F;
//     let mh = -inv * H;
//
//     let state_matrix = Matrix4::new(
//         0.0, 0.0, 1.0, 0.0,
//         0.0, 0.0, 0.0, 1.0,
//         mg.m11, mg.m12, mf.m11, mf.m12,
//         mg.m21, mg.m22, mf.m21, mf.m22,
//     );
//
//     let u_matrix = Vector4::new(0.0, 0.0, mh.x, mh.y);
//
//     let dx = state_matrix * Vector4::new(phi, theta, d_phi, d_theta) + u_matrix * vs;
//
//     let x = dx * dt;
//
//
//     let K = Matrix2x4::new(
//         self.radius, 0.0, 0.0, 0.0,
//         0.0, 1.0, 0.0, 0.0
//     );
//     let y = K * x;
//
//
//     Vector2::new(y.x, y.y)
// }
// }