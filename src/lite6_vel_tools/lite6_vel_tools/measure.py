"""Labwork 3 - measurement tool for the velocity control of the Lite 6.

This is the Part C tool: it is a package of its own (``lite6_vel_tools``), it
does NOT touch ``lite6_velocity``, and it only listens. While ``vel_node`` moves
the arm along the circle, this node records, for every ``/joint_states`` sample:

    * the ACTUAL pose of the end-effector, as the handout asks (Part C): the
      pose reported by the controller (``/ufactory/robot_states``) on the
      robot, the tf ``link_base -> link_eef`` in Gazebo; the Labwork 1 forward
      kinematics of the measured angles is used only if neither is available,
      and is also stored next to it for comparison;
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
try:
    import tf2_ros                      # pose in Gazebo (Part C)
    from rclpy.time import Time
except ImportError:
    tf2_ros = None
try:
    from xarm_msgs.msg import RobotMsg  # pose reported by the controller (robot)
except ImportError:
    RobotMsg = None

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


def stamp_s(stamp):
    """Seconds of a builtin_interfaces/Time (0.0 if unset)."""
    return stamp.sec + stamp.nanosec * 1e-9


def rpy_to_matrix(roll, pitch, yaw):
    """R = Rz(yaw) Ry(pitch) Rx(roll): X-Y-Z fixed angles, as the controller reports them."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp,     cp * sr,                cp * cr],
    ])


class MeasureNode(Node):
    """Listens to vel_node and records the tracking error along the circle."""

    def __init__(self):
        super().__init__('vel_measure')
        self.declare_parameter('out', '')           # base name of the output files
        self.declare_parameter('autostop', True)    # stop when the run ends
        # where the actual pose comes from: auto = robot_states if it arrives
        # (robot), else tf (Gazebo), else forward kinematics
        self.declare_parameter('source', 'auto')    # auto | robot_states | tf | fk
        self.declare_parameter('alpha_dot', math.pi / 2)   # rad/s, as in vel_node

        out = str(self.get_parameter('out').value)
        self.base = out or 'lite6_vel_' + datetime.now().strftime('%Y%m%d_%H%M%S')
        self.autostop = bool(self.get_parameter('autostop').value)
        self.source = str(self.get_parameter('source').value)
        self.alpha_dot = float(self.get_parameter('alpha_dot').value)
        self.ctrl_T = None          # latest pose reported by the controller
        self.ctrl_t = None
        self.src_logged = False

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
        self.tf_buffer = None
        if tf2_ros is not None and self.source in ('auto', 'tf'):
            self.tf_buffer = tf2_ros.Buffer()
            self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        if RobotMsg is not None and self.source in ('auto', 'robot_states'):
            self.create_subscription(RobotMsg, '/ufactory/robot_states', self.on_robot_states, 10)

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

    def on_robot_states(self, msg):
        """Pose of link_eef from the pose reported by the controller.

        The controller reports the TCP: [x, y, z, roll, pitch, yaw], with the
        TCP offset it applies in msg.offset (same units). link_eef = TCP *
        inverse(offset), so a tool configured on the robot does not bias the
        metrics. Units are read from the values (mm or m, deg or rad).
        """
        pose = [float(v) for v in msg.pose]
        if len(pose) < 6:
            return
        xyz, rpy = np.array(pose[:3]), np.array(pose[3:6])
        scale = 1e-3 if np.max(np.abs(xyz)) > 2.0 else 1.0          # mm -> m
        deg = np.max(np.abs(rpy)) > 2 * math.pi + 0.1                 # deg -> rad
        if deg:
            rpy = np.radians(rpy)
        T = np.eye(4)
        T[:3, :3] = rpy_to_matrix(*rpy)
        T[:3, 3] = xyz * scale
        off = [float(v) for v in getattr(msg, 'offset', [])]
        if len(off) >= 6:
            oxyz, orpy = np.array(off[:3]) * scale, np.array(off[3:6])
            if deg:
                orpy = np.radians(orpy)
            T_off = np.eye(4)
            T_off[:3, :3] = rpy_to_matrix(*orpy)
            T_off[:3, 3] = oxyz
            T = T @ np.linalg.inv(T_off)
            if not getattr(self, 'off_logged', False):
                self.get_logger().info(f'controller TCP offset {off} (removed to get link_eef)')
                self.off_logged = True
        self.ctrl_T, self.ctrl_t = T, self.clock_s()
        self.ctrl_stamp = stamp_s(msg.header.stamp)

    def actual_pose(self, T_fk, js_stamp):
        """The measured pose of link_eef in link_base, where it came from, and
        the time it refers to (its own stamp: e_s compares p(t) with p_d(t) at
        that same instant, not at the time the message happened to arrive)."""
        if (self.source in ('auto', 'robot_states') and self.ctrl_T is not None
                and self.clock_s() - self.ctrl_t < 0.5):
            return self.ctrl_T, 'robot_states', self.ctrl_stamp or self.clock_s()
        if self.tf_buffer is not None and self.source in ('auto', 'tf'):
            try:
                tr = self.tf_buffer.lookup_transform(BASE_FRAME, 'link_eef', Time())
                T = np.eye(4)
                o, p = tr.transform.rotation, tr.transform.translation
                T[:3, :3] = quat_to_matrix(o.x, o.y, o.z, o.w)
                T[:3, 3] = [p.x, p.y, p.z]
                return T, 'tf', stamp_s(tr.header.stamp) or self.clock_s()
            except Exception:
                pass
        return T_fk, 'fk', js_stamp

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
        js_stamp = stamp_s(msg.header.stamp) or self.clock_s()
        t = js_stamp - self.t0                      # time of these angles

        # joint speeds: prefer the driver's own, else finite differences
        vel = dict(zip(msg.name, msg.velocity)) if msg.velocity else {}
        if all(n in vel for n in JOINT_NAMES):
            qd = np.array([vel[n] for n in JOINT_NAMES], dtype=float)
        elif self.prev is not None and t > self.prev[0]:
            qd = (q - self.prev[1]) / (t - self.prev[0])
        else:
            qd = np.zeros(6)
        self.prev = (t, q)

        T_fk = forward_kinematics(q)                # LW1 FK of the measured angles
        T_act, src, pose_stamp = self.actual_pose(T_fk, js_stamp)   # robot_states / tf / fk
        t_pose = pose_stamp - self.t0               # time the measured pose refers to
        if not self.src_logged:
            self.get_logger().info(f'actual pose taken from: {src}')
            self.src_logged = True
        e = pose_error(T_act, self.T_ref)           # [p_d - p_act ; rotvec], in {0}
        e_xy = float(math.hypot(e[0], e[1]))        # horizontal (in-plane) error
        e_z = float(e[2])                           # vertical error
        e_pos = float(np.linalg.norm(e[:3]))        # total position error
        e_ang = float(np.linalg.norm(e[3:]))        # orientation error (rad)
        sigma = float(np.linalg.svd(jacobian(q), compute_uv=False).min())

        self.rows.append(dict(
            t=t_pose,
            ref_x=float(self.T_ref[0, 3]), ref_y=float(self.T_ref[1, 3]), ref_z=float(self.T_ref[2, 3]),
            act_x=float(T_act[0, 3]), act_y=float(T_act[1, 3]), act_z=float(T_act[2, 3]),
            e_pos=e_pos, e_xy=e_xy, e_z=e_z, e_ang=e_ang, sigma=sigma,
            qd_max=float(np.max(np.abs(qd))),
            q=q.tolist(), qd=qd.tolist(),
            src=src, fk_x=float(T_fk[0, 3]), fk_y=float(T_fk[1, 3]), fk_z=float(T_fk[2, 3]),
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
            self.compute_handout_metrics()
            self.write_csv()
            self.write_plots(status)
            self.print_summary(status)
        if self.autostop and rclpy is not None and rclpy.ok():
            rclpy.shutdown()                        # ends spin() in main()

    def compute_handout_metrics(self):
        """Add the Table-3 errors er (radial) and ez (height) to every sample.

        The desired points p_d lie on the circle, so the centre and radius are
        recovered by an algebraic (Kasa) fit of the reference (ref_x, ref_y);
        the height is the mean ref_z. No parameters needed, works for any
        circle (named or the group's own).
            er = sqrt((x-cx)^2 + (y-cy)^2) - r      ez = z - cz
        (es = tracking error and e_theta = orientation error are already stored
        as e_pos and e_ang.)
        """
        ref = np.array([[r['ref_x'], r['ref_y']] for r in self.rows])
        cz = float(np.mean([r['ref_z'] for r in self.rows]))
        if len(ref) >= 3:
            A = np.column_stack([2.0 * ref[:, 0], 2.0 * ref[:, 1], np.ones(len(ref))])
            bb = ref[:, 0] ** 2 + ref[:, 1] ** 2
            sol, *_ = np.linalg.lstsq(A, bb, rcond=None)
            cx, cy = float(sol[0]), float(sol[1])
            radius = math.sqrt(max(sol[2] + cx * cx + cy * cy, 0.0))
        else:                                       # too few points to fit
            cx = cy = radius = float('nan')
        self.circle = (cx, cy, cz, radius)
        for r in self.rows:
            r['er'] = math.hypot(r['act_x'] - cx, r['act_y'] - cy) - radius
            r['ez'] = r['act_z'] - cz
            # e_s with the desired point at the same instant: p_d(t), start at angle 0
            a = self.alpha_dot * r['t']
            r['es'] = math.sqrt((r['act_x'] - cx - radius * math.cos(a)) ** 2
                                + (r['act_y'] - cy - radius * math.sin(a)) ** 2
                                + (r['act_z'] - cz) ** 2)

    def write_csv(self):
        path = self.base + '.csv'
        cols = ['t', 'ref_x', 'ref_y', 'ref_z', 'act_x', 'act_y', 'act_z',
                'er', 'ez', 'es', 'e_pos', 'e_xy', 'e_z', 'e_ang', 'sigma', 'qd_max'] \
            + [f'q{i + 1}' for i in range(6)] + [f'qd{i + 1}' for i in range(6)] \
            + ['src', 'fk_x', 'fk_y', 'fk_z']
        with open(path, 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(cols)
            for r in self.rows:
                w.writerow([r['t'], r['ref_x'], r['ref_y'], r['ref_z'],
                            r['act_x'], r['act_y'], r['act_z'],
                            r['er'], r['ez'], r['es'],
                            r['e_pos'], r['e_xy'], r['e_z'], r['e_ang'],
                            r['sigma'], r['qd_max'], *r['q'], *r['qd'],
                            r['src'], r['fk_x'], r['fk_y'], r['fk_z']])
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

        # handout errors (Table 3): er radial, ez height, es tracking
        ax[0, 1].plot(t, get('er') * 1e3, label='er (radial)')
        ax[0, 1].plot(t, np.abs(get('ez')) * 1e3, label='|ez| (height)')
        ax[0, 1].plot(t, get('es') * 1e3, label='es (tracking)')
        ax[0, 1].set_title('errors er / ez / es'); ax[0, 1].set_xlabel('t [s]')
        ax[0, 1].set_ylabel('error [mm]'); ax[0, 1].legend()

        # orientation error over time (e_theta)
        ax[0, 2].plot(t, np.degrees(get('e_ang')))
        ax[0, 2].set_title('orientation error e_theta'); ax[0, 2].set_xlabel('t [s]')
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
        er = np.array([r['er'] for r in self.rows])
        ez = np.array([r['ez'] for r in self.rows])
        es = np.array([r['es'] for r in self.rows])
        e_ang = np.array([r['e_ang'] for r in self.rows])
        sigma = np.array([r['sigma'] for r in self.rows])
        qd_max = np.array([r['qd_max'] for r in self.rows])
        self.get_logger().info(
            f"summary ({status}, {len(self.rows)} samples, pose from "
            f"{sorted(set(r['src'] for r in self.rows))}), Table-3 maxima: "
            f"|er| {np.abs(er).max() * 1e3:.2f} mm, |ez| {np.abs(ez).max() * 1e3:.2f} mm, "
            f"e_theta {math.degrees(e_ang.max()):.3f} deg, es {es.max() * 1e3:.2f} mm; "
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
