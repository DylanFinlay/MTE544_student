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


    # body twist (vx, vy, w) -> wheel angular speeds [rad/s], numpy array (fl, fr, rl, rr)
    def inverse_kinematics(self, vx, vy, w):
        # TODO Part 1: implement the inverse kinematics
        # (body twist -> wheel angular velocities in order).

        # Wheel centre positions based on robot frame, base_link (Given in ReadMe):
        FL_x, FL_y = self.lx, self.ly # Front Left wheel
        FR_x, FR_y = self.lx, -self.ly # Front Right wheel
        RL_x, RL_y = -self.lx, self.ly # Rear Left wheel
        RR_x, RR_y = -self.lx, -self.ly # Rear Right wheel

        # The gamma angle, which is the 'roller axes at ground contact' is given for each wheel as +/- 45 degrees (aka pi/4), 
        # and the tan of these angles is used for the calculation of G(theta) after.
        # GIVENS: FL_gamma = RR_gamma = -45 degrees AND FR_gamma = RL_gamma = 45 degrees
        FL_tan_gamma = RR_tan_gamma = -1 # tan(-45 degrees) = -1
        FR_tan_gamma = RL_tan_gamma = 1 # tan(45 degrees) = 1

        '''
        Steps behind constructing the 4x4 transformation matrix G(theta).

        G(theta) ultimately gives us the relationship to calculate wheel angular speeds: [u1, u2, u3, u4]^T = (1/r) * G(theta) * [vx, vy, w]^T .

        G(Theta) can be written in the base form where each row represents the multiplied [1, tan(gamma_i)] * g_i where the general form for g_i is used (derived in modeling 5 lecture).
        This math is simplified since the given body twist (vx, vy, w) is in the robot frame. So theta=0 and cos(theta)=1, sin(theta)=0. Giving:

        g_i = np.array([[1, 0, -y_i],
                        [0, 1, x_i]
        ])

        So in the multiplication step, [1, tan(gamma_i)] * g_i , we can easily determine the format for each row:

        [1, tan(gamma_i)] * g_i = [1, tan(gamma_i), -y_i + (x_i * tan(gamma_i))]

        Since tan(gamma_i) is either 1 or -1, we could write these values directly for each row/wheel. 
        However, I left the Wheel_tan_gamma variables to show the math.
        '''
        G = np.array([
            [1, FL_tan_gamma, -FL_y + (FL_x * FL_tan_gamma)], # Front Left wheel
            [1, FR_tan_gamma, -FR_y + (FR_x * FR_tan_gamma)], # Front Right wheel
            [1, RL_tan_gamma, -RL_y + (RL_x * RL_tan_gamma)], # Rear Left wheel
            [1, RR_tan_gamma, -RR_y + (RR_x * RR_tan_gamma)] # Rear Right wheel
        ])

        wheel_speeds = (1 / self.r) * G @ np.array([vx, vy, w])

        return wheel_speeds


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
                            ("turn CCW", (0, 0, 1.0)), ("combined", (0.2, -0.1, 0.5))]:
            wheels=kin.inverse_kinematics(*twist)
            print(f"{name:12s} twist (vx, vy, w) = {twist} -> wheels [fl, fr, rl, rr] (rad/s) = {np.round(wheels, 3)}")
