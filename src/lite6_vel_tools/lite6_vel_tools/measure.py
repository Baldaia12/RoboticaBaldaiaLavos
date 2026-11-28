"""Labwork 3 - measurement tool for the velocity control of the Lite 6.

This is the Part C tool: it is a package of its own (``lite6_vel_tools``), it
does NOT touch ``lite6_velocity``, and it only listens. While ``vel_node`` moves
the arm along the circle, this node records, for every ``/joint_states`` sample:

    * the ACTUAL pose of the end-effector, from your Labwork 1 forward
      kinematics applied to the measured joint angles;
    * the DESIRED pose, taken from ``/lite6_vel/reference`` (what ``vel_node``
      publishes);
    * the tracking error between the two, split into a horizontal (in-plane)
      part, a vertical (z) part and an orientation part;
    * the joint speeds (from ``/joint_states`` if the driver reports them, else
      by finite differences of the angles);
    * the smallest singular value sigma(J) of the Jacobian, the distance to a
      singularity.

It records only while ``/lite6_vel/status`` is ``running``. When the run ends
(``done``, ``singular``, ``too_fast``) it writes a CSV and, if matplotlib is
installed, a PNG of the plots, and stops.

Run it in a THIRD terminal, next to ``vel_node`` (Gazebo: add
``--ros-args -p use_sim_time:=true`` so its clock matches the simulation):

    ros2 run lite6_vel_tools measure
    ros2 run lite6_vel_tools measure --ros-args -p use_sim_time:=true
    ros2 run lite6_vel_tools measure --ros-args -p out:=C1_closed

``out`` is the base name of the files written (default: a timestamp). Start this
node BEFORE ``vel_node`` publishes ``running`` so the whole circle is captured;
the status topic is latched (TRANSIENT_LOCAL), so starting it a little late
still works.

Conventions: those of Labworks 1-3. Frame {0} = link_base, frame {6} =
link_eef, angles in rad, lengths in m, time in s.
"""

import csv
import math
import os
from datetime import datetime

import numpy as np

# Reuse, unchanged, the maths the control node and Labwork 1 already provide, so
# "actual pose" and the Jacobian are computed exactly as in the controller.
from lite6_kinematics.forward_kinematics import forward_kinematics
from lite6_velocity.velocity_control import (
    jacobian, pose_error, JOINT_NAMES, BASE_FRAME, QDOT_MAX, SIGMA_MIN,
)

try:
    import rclpy
    from geometry_msgs.msg import PoseStamped
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from sensor_msgs.msg import JointState
    from std_msgs.msg import String
except ImportError:         # lets the file be imported/byte-compiled without ROS
    rclpy = None
    Node = object

TERMINAL = ('done', 'singular', 'too_fast', 'unreachable')


def quat_to_matrix(x, y, z, w):
    """3x3 rotation matrix of a (x, y, z, w) quaternion (geometry_msgs order)."""
    n = math.sqrt(x * x + y * y + z * z + w * w)
    if n == 0.0:
        return np.eye(3)
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w),     2 * (x * z + y * w)],
        [2 * (x * y + z * w),     1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w),     2 * (y * z + x * w),     1 - 2 * (x * x + y * y)],
    ])


class MeasureNode(Node):
    """Listens to vel_node and records the tracking error along the circle."""

    def __init__(self):
        super().__init__('vel_measure')
        self.declare_parameter('out', '')           # base name of the output files
        self.declare_parameter('autostop', True)    # stop when the run ends

        out = str(self.get_parameter('out').value)
        self.base = out or 'lite6_vel_' + datetime.now().strftime('%Y%m%d_%H%M%S')
        self.autostop = bool(self.get_parameter('autostop').value)

        # --- state ---------------------------------------------------------
        self.T_ref = None           # latest desired pose (4, 4), from /reference
        self.recording = False      # True only while status == 'running'
        self.t0 = None              # clock time the recording started
        self.prev = None            # (t, q) of the previous sample, for d q / d t
        self.rows = []              # one dict per recorded sample
        self.finished = False

        # --- subscriptions (status latched, like the publisher) ------------
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(JointState, '/joint_states', self.on_joint, 10)
        self.create_subscription(PoseStamped, '/lite6_vel/reference', self.on_ref, 10)
        self.create_subscription(String, '/lite6_vel/status', self.on_status, latched)

        self.get_logger().info(
            f"measuring; files will be '{self.base}.csv' (+ .png) in {os.getcwd()}")

    # -----------------------------------------------------------------------
    def clock_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_ref(self, msg):
        """Remember the latest desired pose published by vel_node."""
        T = np.eye(4)
        p, o = msg.pose.position, msg.pose.orientation
        T[:3, :3] = quat_to_matrix(o.x, o.y, o.z, o.w)
        T[:3, 3] = [p.x, p.y, p.z]
        self.T_ref = T

    def on_status(self, msg):
        """Start recording on 'running'; finish on a terminal status.

        A terminal status ('done', 'singular'...) received BEFORE we ever saw
        'running' is stale: it is the latched status of an earlier run, still
        held on the (TRANSIENT_LOCAL) topic by a vel_node that is still alive.
        Ignore it and keep waiting for a fresh 'running'.
        """
        status = msg.data
        if status == 'running' and not self.recording and not self.finished:
            self.recording = True
            self.t0 = self.clock_s()
            self.get_logger().info("status 'running': recording started")
        elif status in TERMINAL and self.recording and not self.finished:
            self.get_logger().info(f"status '{status}': finishing")
            self.finish(status)
        elif status in TERMINAL and not self.recording and not self.finished:
            self.get_logger().info(
                f"ignoring stale '{status}' from an earlier run; waiting for a fresh 'running'")

    def on_joint(self, msg):
        """One row per joint state, while running and a reference is known."""
        if not self.recording or self.T_ref is None or self.finished:
            return
        pos = dict(zip(msg.name, msg.position))
        if not all(n in pos for n in JOINT_NAMES):
            return                                  # not a state of this arm
        q = np.array([pos[n] for n in JOINT_NAMES], dtype=float)
        t = self.clock_s() - self.t0

        # joint speeds: prefer the driver's own, else finite differences
        vel = dict(zip(msg.name, msg.velocity)) if msg.velocity else {}
        if all(n in vel for n in JOINT_NAMES):
            qd = np.array([vel[n] for n in JOINT_NAMES], dtype=float)
        elif self.prev is not None and t > self.prev[0]:
            qd = (q - self.prev[1]) / (t - self.prev[0])
        else:
            qd = np.zeros(6)
        self.prev = (t, q)

        T_act = forward_kinematics(q)               # actual pose, your LW1 FK
        e = pose_error(T_act, self.T_ref)           # [p_d - p_act ; rotvec], in {0}
        e_xy = float(math.hypot(e[0], e[1]))        # horizontal (in-plane) error
        e_z = float(e[2])                           # vertical error
        e_pos = float(np.linalg.norm(e[:3]))        # total position error
        e_ang = float(np.linalg.norm(e[3:]))        # orientation error (rad)
        sigma = float(np.linalg.svd(jacobian(q), compute_uv=False).min())

        self.rows.append(dict(
            t=t,
            ref_x=float(self.T_ref[0, 3]), ref_y=float(self.T_ref[1, 3]), ref_z=float(self.T_ref[2, 3]),
            act_x=float(T_act[0, 3]), act_y=float(T_act[1, 3]), act_z=float(T_act[2, 3]),
            e_pos=e_pos, e_xy=e_xy, e_z=e_z, e_ang=e_ang, sigma=sigma,
            qd_max=float(np.max(np.abs(qd))),
            q=q.tolist(), qd=qd.tolist(),
        ))

    # -----------------------------------------------------------------------
    def finish(self, status):
        """Write the CSV and the plots, then (if autostop) stop the node."""
        if self.finished:
            return
        self.finished = True
        self.recording = False
        if not self.rows:
            self.get_logger().warn('no samples recorded (did vel_node reach "running"?)')
        else:
            self.write_csv()
            self.write_plots(status)
            self.print_summary(status)
        if self.autostop and rclpy is not None and rclpy.ok():
            rclpy.shutdown()                        # ends spin() in main()

    def write_csv(self):
        path = self.base + '.csv'
        cols = ['t', 'ref_x', 'ref_y', 'ref_z', 'act_x', 'act_y', 'act_z',
                'e_pos', 'e_xy', 'e_z', 'e_ang', 'sigma', 'qd_max'] \
            + [f'q{i + 1}' for i in range(6)] + [f'qd{i + 1}' for i in range(6)]
        with open(path, 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(cols)
            for r in self.rows:
                w.writerow([r['t'], r['ref_x'], r['ref_y'], r['ref_z'],
                            r['act_x'], r['act_y'], r['act_z'],
                            r['e_pos'], r['e_xy'], r['e_z'], r['e_ang'],
                            r['sigma'], r['qd_max'], *r['q'], *r['qd']])
        self.get_logger().info(f'wrote {path} ({len(self.rows)} rows)')

    def write_plots(self, status):
        try:
            import matplotlib
            matplotlib.use('Agg')                   # no display needed
            import matplotlib.pyplot as plt
        except ImportError:
            self.get_logger().warn('matplotlib not installed: CSV only, no PNG')
            return
        t = np.array([r['t'] for r in self.rows])
        get = lambda k: np.array([r[k] for r in self.rows])
        qd = np.array([r['qd'] for r in self.rows])         # (N, 6)

        fig, ax = plt.subplots(2, 3, figsize=(15, 8))
        fig.suptitle(f'Lite 6 velocity control - {self.base} (ended: {status})')

        # path in the horizontal plane: desired vs actual
        ax[0, 0].plot(get('ref_x'), get('ref_y'), '--', label='desired')
        ax[0, 0].plot(get('act_x'), get('act_y'), label='actual')
        ax[0, 0].set_title('path in x-y'); ax[0, 0].set_xlabel('x [m]')
        ax[0, 0].set_ylabel('y [m]'); ax[0, 0].axis('equal'); ax[0, 0].legend()

        # position error over time
        ax[0, 1].plot(t, get('e_pos') * 1e3, label='|e| total')
        ax[0, 1].plot(t, get('e_xy') * 1e3, label='in-plane')
        ax[0, 1].plot(t, np.abs(get('e_z')) * 1e3, label='|z|')
        ax[0, 1].set_title('position error'); ax[0, 1].set_xlabel('t [s]')
        ax[0, 1].set_ylabel('error [mm]'); ax[0, 1].legend()

        # orientation error over time
        ax[0, 2].plot(t, np.degrees(get('e_ang')))
        ax[0, 2].set_title('orientation error'); ax[0, 2].set_xlabel('t [s]')
        ax[0, 2].set_ylabel('error [deg]')

        # joint speeds, with the limit
        for i in range(6):
            ax[1, 0].plot(t, qd[:, i], label=f'q{i + 1}')
        ax[1, 0].axhline(QDOT_MAX, color='k', ls=':'); ax[1, 0].axhline(-QDOT_MAX, color='k', ls=':')
        ax[1, 0].set_title('joint speeds (: QDOT_MAX)'); ax[1, 0].set_xlabel('t [s]')
        ax[1, 0].set_ylabel('rad/s'); ax[1, 0].legend(ncol=2, fontsize=8)

        # largest joint speed
        ax[1, 1].plot(t, get('qd_max'))
        ax[1, 1].axhline(QDOT_MAX, color='k', ls=':', label='QDOT_MAX')
        ax[1, 1].set_title('largest |joint speed|'); ax[1, 1].set_xlabel('t [s]')
        ax[1, 1].set_ylabel('rad/s'); ax[1, 1].legend()

        # distance to singularity
        ax[1, 2].plot(t, get('sigma'))
        ax[1, 2].axhline(SIGMA_MIN, color='k', ls=':', label='SIGMA_MIN')
        ax[1, 2].set_title('smallest singular value of J'); ax[1, 2].set_xlabel('t [s]')
        ax[1, 2].set_ylabel('sigma(J)'); ax[1, 2].legend()

        fig.tight_layout()
        path = self.base + '.png'
        fig.savefig(path, dpi=120)
        plt.close(fig)
        self.get_logger().info(f'wrote {path}')

    def print_summary(self, status):
        e_pos = np.array([r['e_pos'] for r in self.rows])
        e_ang = np.array([r['e_ang'] for r in self.rows])
        sigma = np.array([r['sigma'] for r in self.rows])
        qd_max = np.array([r['qd_max'] for r in self.rows])
        self.get_logger().info(
            f"summary ({status}, {len(self.rows)} samples): "
            f"pos err mean {e_pos.mean() * 1e3:.2f} mm, max {e_pos.max() * 1e3:.2f} mm; "
            f"ori err max {math.degrees(e_ang.max()):.2f} deg; "
            f"min sigma(J) {sigma.min():.3f}; max |qdot| {qd_max.max():.3f} rad/s")


def main(args=None):
    """Entry point of ``ros2 run lite6_vel_tools measure``."""
    if rclpy is None:
        raise RuntimeError('ROS 2 (rclpy) is not available: run this inside the container.')
    rclpy.init(args=args)
    node = MeasureNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.finish('interrupted')                  # flush whatever was captured
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
