import numpy as np


# Mecanum wheel kinematics
#
# The full robot model (wheel positions, roller orientations, chassis) is in
# final_project_handout.pdf, section "The robot".
#
class mecanum_kinematics:


    def __init__(self, wheel_radius=0.05, lx=0.10, ly=0.10, max_wheel_speed=12.0):

        # TODO Part 1: Complete the missing parts
        self.r=wheel_radius
        self.lx=lx
        self.ly=ly
        self.max_wheel_speed=max_wheel_speed

        # Wheel centre positions based on robot frame, base_link (Given in ReadMe):
        self.FL_x, self.FL_y = self.lx, self.ly # Front Left wheel
        self.FR_x, self.FR_y = self.lx, -self.ly # Front Right wheel
        self.RL_x, self.RL_y = -self.lx, self.ly # Rear Left wheel
        self.RR_x, self.RR_y = -self.lx, -self.ly # Rear Right wheel

        # The gamma angle, which is the 'roller axes at ground contact' is given for each wheel as +/- 45 degrees (aka pi/4), 
        # and the tan of these angles is used for the calculation of G(theta) after.
        # GIVENS: FL_gamma = RR_gamma = -45 degrees AND FR_gamma = RL_gamma = 45 degrees
        self.FL_tan_gamma = self.RR_tan_gamma = -1 # tan(-45 degrees) = -1
        self.FR_tan_gamma = self.RL_tan_gamma = 1 # tan(45 degrees) = 1


    # body twist (vx, vy, w) -> wheel angular speeds [rad/s], numpy array (fl, fr, rl, rr)
    def inverse_kinematics(self, vx, vy, w):
        # TODO Part 1: implement the inverse kinematics
        # (body twist -> wheel angular velocities in order).

        '''
        Detailed steps behind constructing the 4x3 transformation matrix G(theta), using the general form derived in the modeling 5 lecture.
        G(theta) ultimately gives us the relationship to calculate wheel angular speeds: [u1, u2, u3, u4]^T = (1/r) * G(theta) * [vx, vy, w]^T 

        G(Theta) can be written in the base form where each row represents the multiplied:  [1, tan(gamma_i)] * g_i 
        This math uses the base form of g_i but it is simplified since the given body twist (vx, vy, w) is in the robot frame, which means theta=0. 
        And each of the four wheels are aligned with the robot frame, giving beta_i=0 for all 4 wheels.
        And so...  cos(theta+beta) = cos(0) = 1, sin(theta+beta) = sin(0) = 0. This simplifies g_i so:

        g_i = np.array([[1, 0, -y_i],
                        [0, 1, x_i]
        ])

        So in the multiplication step, [1, tan(gamma_i)] * g_i , we can easily determine the 1x3 format for each row/wheel:

        [1, tan(gamma_i)] * g_i = [1, tan(gamma_i), -y_i + (x_i * tan(gamma_i))]

        Since tan(gamma_i) is a known 1 or -1 for each wheel, and x_i and y_i are known for each weheel, we could write these values directly for each row/wheel. 
        However, I left the variables in matrix G to show the math.

        Note: This matrix could have also been derived using v_wheel_i = w_hat * p_i + v where p_i is wheel center,
        and then u_i = (1/r) * (vx_i + vy_i * tan(gamma_i)) where vx_i and vy_i are the components of v_wheel_i.
        '''

        # The 4x3 transformation matrix G(theta) that relates body twist to the wheel angular speeds. 
        # Since theta is always 0 in this system, the matrix is just a constant matrix G.
        # Each row corresponds to a wheel. The columns correspond to the components of the body twist (vx, vy, w).
        G = np.array([
            [1, self.FL_tan_gamma, -self.FL_y + (self.FL_x * self.FL_tan_gamma)], # Front Left wheel
            [1, self.FR_tan_gamma, -self.FR_y + (self.FR_x * self.FR_tan_gamma)], # Front Right wheel
            [1, self.RL_tan_gamma, -self.RL_y + (self.RL_x * self.RL_tan_gamma)], # Rear Left wheel
            [1, self.RR_tan_gamma, -self.RR_y + (self.RR_x * self.RR_tan_gamma)] # Rear Right wheel
        ])

        # The desired wheel angular speeds [rad/s] as a numpy array (fl, fr, rl, rr)
        # Using the previously mentioned, [u1, u2, u3, u4]^T = (1/r) * G * [vx, vy, w]^T
        wheel_angular_speeds = (1 / self.r) * G @ np.array([vx, vy, w])

        return wheel_angular_speeds


    # Scale ALL the wheels by the same factor so that the fastest one respects
    # max_wheel_speed. Clipping each wheel on its own would change the ratios between
    # the wheels, and the robot would move in another direction than the one commanded.
    def saturate(self, wheel_speeds):
        wheel_speeds=np.asarray(wheel_speeds, dtype=float)
        peak=np.max(np.abs(wheel_speeds))
        if peak > self.max_wheel_speed:
            wheel_speeds=wheel_speeds * (self.max_wheel_speed / peak)
        return wheel_speeds


    # True when Part 1 is done: lx and ly are set and inverse_kinematics() returns 4 numbers
    def is_implemented(self):
        if self.lx is Ellipsis or self.ly is Ellipsis:
            return False
        out=self.inverse_kinematics(0.0, 0.0, 0.0)
        return out is not None and out is not Ellipsis and np.size(out) == 4


if __name__=="__main__":
    # self-test: the wheel speeds for a few body twists. Check them against the robot model
    # (handout), then drive with teleop_wheels.py: 'w' forward, 'a' strafe LEFT, 'q' turn CCW.
    kin=mecanum_kinematics()

    if not kin.is_implemented():
        print("TODO Part 1: complete mecanum_kinematics in kinematics.py (lx, ly, inverse_kinematics())")
    else:
        for name, twist in [("forward", (0.3, 0, 0)), ("strafe left", (0, 0.3, 0)),
                            ("turn CCW", (0, 0, 1.0)), ("combined", (0.2, -0.1, 0.5)),
                            ("yolo", (0.6, 0.2, 0))]:
            wheels=kin.inverse_kinematics(*twist)
            print(f"{name:12s} twist (vx, vy, w) = {twist} -> wheels [fl, fr, rl, rr] (rad/s) = {np.round(wheels, 3)}")

        # Quick test of saturation
        test_twist = (0.6, 0.2, 0)
        wheel_speeds = kin.inverse_kinematics(*test_twist)
        print(f"Original wheel speeds: {wheel_speeds}")
        print(f"Saturated wheel speeds: {kin.saturate(wheel_speeds)}")