"""Labwork 3, analysis E.3 - follow the circle by inverse kinematics.

A tool of the group, outside ``lite6_velocity``. It behaves exactly like
``vel_node`` (same parameters, same move to the start, same topics
/lite6_vel/reference and /lite6_vel/status, so ``measure`` records it the same
way), except for the control step: in every period it sends, instead of
Theta_k + DT * Theta_dot_k, the inverse-kinematics solution of T_d(t_k) selected
by the Labwork 2 ``select_solution`` (the one nearest to the measured angles),
to be reached in DT.

It stops with 'unreachable' if T_d(t_k) has no executable solution, and with
'too_fast' if reaching the selected solution in DT needs a joint speed above
qdot_max - which is what happens when the selected solution belongs to another
arm configuration (a jump of the joints, see E.3).

    ros2 run lite6_vel_tools ik_follow --ros-args -p use_sim_time:=true -p circle:=C1 -p laps:=3
"""

import numpy as np

from lite6_ik.inverse_kinematics import inverse_kinematics, select_solution
from lite6_velocity.velocity_control import VelocityNode, circle_reference

try:
    import rclpy
    from rclpy.executors import ExternalShutdownException
except ImportError:
    rclpy = None


class IkFollowNode(VelocityNode):
    """VelocityNode with the control step replaced by inverse kinematics."""

    def on_timer(self) -> None:
        if self.phase != 'running':
            return super().on_timer()               # start, and the stopped states

        t = self.clock_s() - self.t0
        if t >= self.total_time:                    # laps full turns done
            self.set_status('done')
            self.phase = 'done'
            return

        T_d, _ = circle_reference(t, self.c, self.r, self.alpha_dot)
        self.publish_reference(T_d)

        solutions = inverse_kinematics(T_d)
        q_target = select_solution(solutions, self.q) if solutions else None
        if q_target is None:                        # no executable solution
            self.set_status('unreachable')
            self.phase = 'unreachable'
            return

        if np.max(np.abs(q_target - self.q)) / self.dt > self.qdot_max:
            self.set_status('too_fast')             # e.g. a change of configuration
            self.phase = 'too_fast'
            return

        self.send_target(q_target, self.dt)


def main(args=None):
    """Entry point of ``ros2 run lite6_vel_tools ik_follow``."""
    if rclpy is None:
        raise RuntimeError('ROS 2 (rclpy) is not available: run this inside the container.')
    rclpy.init(args=args)
    node = IkFollowNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
