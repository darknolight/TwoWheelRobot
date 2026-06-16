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

    /// Calculates [dd_phi, dd_theta] for a specified voltage.
    pub fn calculate_acceleration(
        &self,
        voltage: f32,
    ) -> Option<Vector2<f32>> {
        let q = Vector2::new(self.phi, self.theta);
        let d_q = Vector2::new(self.d_phi, self.d_theta);

        let e = self.calculate_inertia_matrix();
        let f = self.calculate_damping_matrix();
        let g = self.calculate_position_matrix();
        let h = self.calculate_input_vector();

        // E * dd_q = H*v - F*d_q - G*q
        let rhs = h * voltage - f * d_q - g * q;

        // Solving E*dd_q = rhs is better than explicitly calculating E^-1.
        e.lu().solve(&rhs)
    }

    pub fn calculate_balance_velocity(&self) -> Vector2<f32> {
        let q = Vector2::new(self.phi, self.theta);
        let d_q = Vector2::new(self.d_phi, self.d_theta);
        let dd_q = Vector2::new(self.dd_phi, self.dd_theta);

        let e = self.calculate_inertia_matrix();
        let f = self.calculate_damping_matrix();
        let g = self.calculate_position_matrix();
        let h = self.calculate_input_vector();

        // E * dd_q = H*v - F*d_q - G*q
        let velocity = e * dd_q + f * d_q + g * q;

        // Solving E*dd_q = rhs is better than explicitly calculating E^-1.
        Vector2::new(-velocity.x, -velocity.y)
    }

    /// Finds a voltage that produces the desired theta acceleration.
    pub fn calculate_balance_voltage(
        &self,
        theta_reference: f32,
        kp: f32,
        kd: f32,
        max_voltage: f32,
    ) -> Option<f32> {
        let q = Vector2::new(self.phi, self.theta);
        let d_q = Vector2::new(self.d_phi, self.d_theta);

        let e = self.calculate_inertia_matrix();
        let f = self.calculate_damping_matrix();
        let g = self.calculate_position_matrix();
        let h = self.calculate_input_vector();

        let lu = e.lu();

        /*
         * Without voltage:
         *
         * dd_q = E^-1(-F*d_q - G*q)
         */
        let natural_acceleration =
            lu.solve(&(-f * d_q - g * q))?;

        /*
         * Acceleration produced per volt:
         *
         * input_gain = E^-1 H
         */
        let input_gain = lu.solve(&h)?;

        let theta_voltage_gain = input_gain.y;

        if theta_voltage_gain.abs() < 1.0e-6 {
            return None;
        }

        let theta_error = self.theta - theta_reference;

        // Desired second-order stable tilt dynamics:
        //
        // dd_theta + kd*d_theta + kp*theta_error = 0
        let desired_dd_theta =
            -kp * theta_error
                -kd * self.d_theta;

        /*
         * dd_theta =
         * natural_acceleration.y
         * + theta_voltage_gain * voltage
         *
         * Solve this equation for voltage.
         */
        let voltage =
            (desired_dd_theta - natural_acceleration.y)
                / theta_voltage_gain;

        Some(voltage.clamp(-max_voltage, max_voltage))
    }

    /// Updates voltage, acceleration, velocity, and position.
    pub fn step(
        &mut self,
        dt: f32,
        theta_reference: f32,
        kp: f32,
        kd: f32,
        max_voltage: f32,
    ) -> Result<(), &'static str> {

        if dt <= 0.0 {
            return Err("dt must be greater than zero");
        }

        self.voltage = self
            .calculate_balance_voltage(
                theta_reference,
                kp,
                kd,
                max_voltage,
            )
            .ok_or("could not calculate controller voltage")?;

        let acceleration = self
            .calculate_acceleration(self.voltage)
            .ok_or("inertia matrix is singular")?;

        self.dd_phi = acceleration.x;
        self.dd_theta = acceleration.y;

        // Semi-implicit Euler integration.
        self.d_phi += self.dd_phi * dt;
        self.d_theta += self.dd_theta * dt;

        self.phi += self.d_phi * dt;
        self.theta += self.d_theta * dt;

        self.x = self.radius * self.phi;

        Ok(())
    }
}