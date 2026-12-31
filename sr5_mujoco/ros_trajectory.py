#!/usr/bin/env python3
"""Execute a MoveIt/KDL joint trajectory through ROS 2 in the SR5 scene."""

import argparse
import csv
import json
from dataclasses import dataclass
from pathlib import Path
from time import monotonic, sleep

import mujoco
import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.task import Future
from scipy.interpolate import BPoly
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from simulate import JOINT_NAMES, RESULTS, ROOT, SOURCE, Physics

ACTION = 'sr5_arm_controller/follow_joint_trajectory'
# Same robot and controller; only the workpiece scene and the MoveIt trajectory differ.
CASES = {
    'V': (SOURCE, ROOT / 'generated/sr5_scene.xml'),
    'T': (SOURCE.parent / 'sr5_t_welding_demo', ROOT / 'generated/sr5_t_scene.xml'),
}
KICK = (10.0, 10.5)  # s, 10 N on the torch along world +X
RESULT = FollowJointTrajectory.Result


def seconds(duration):
    return duration.sec + duration.nanosec * 1e-9


def duration_message(time_s):
    sec, nanosec = divmod(round(time_s * 1e9), 10**9)
    return Duration(sec=sec, nanosec=nanosec)


def load_csv(path):
    with path.open(newline='') as file:
        rows = csv.DictReader(file)
        columns = ['time_s', *(f'{joint}_rad' for joint in JOINT_NAMES)]
        if rows.fieldnames is None or not set(columns).issubset(rows.fieldnames):
            raise ValueError(f'{path}: expected time_s and joint1_rad through joint6_rad')
        samples = np.array([[float(row[key]) for key in columns] for row in rows])
    if (
        samples.ndim != 2 or not np.isfinite(samples).all()
        or samples[0, 0] < 0 or np.any(np.diff(samples[:, 0]) <= 0)
    ):
        raise ValueError(f'{path}: expected finite samples and strictly increasing nonnegative times')
    return samples


def position_tolerances(entries, default):
    limits = np.full(len(JOINT_NAMES), default)
    for entry in entries:
        if entry.name not in JOINT_NAMES or entry.velocity not in (0.0, -1.0) or entry.acceleration not in (0.0, -1.0):
            raise ValueError('Only named SR5 joint position tolerances are supported')
        if entry.position == -1:
            limits[JOINT_NAMES.index(entry.name)] = np.inf
        elif np.isfinite(entry.position) and entry.position > 0:
            limits[JOINT_NAMES.index(entry.name)] = entry.position
        elif entry.position != 0:
            raise ValueError('Invalid position tolerance')
    return limits


class Reference:
    def __init__(self, request, current, limits):
        trajectory = request.trajectory
        stamp = trajectory.header.stamp
        if stamp.sec or stamp.nanosec:
            raise ValueError('Send an immediate trajectory (header stamp zero)')
        if request.multi_dof_trajectory.points or request.component_path_tolerance or request.component_goal_tolerance:
            raise ValueError('This action controls the six revolute joints only')
        if sorted(trajectory.joint_names) != sorted(JOINT_NAMES) or not trajectory.points:
            raise ValueError('Expected a nonempty trajectory for joint1 through joint6')
        order = [trajectory.joint_names.index(name) for name in JOINT_NAMES]
        points = trajectory.points
        self.times = np.array([seconds(point.time_from_start) for point in points])
        if self.times[0] < 0 or np.any(np.diff(self.times) <= 0):
            raise ValueError('time_from_start must be nonnegative and strictly increasing')
        fields = ['positions']
        if any(point.velocities for point in points):
            fields.append('velocities')
        if any(point.accelerations for point in points):
            if fields[-1] != 'velocities':
                raise ValueError('Accelerations require velocities')
            fields.append('accelerations')
        values = [[getattr(point, field) for field in fields] for point in points]
        if any(point.effort for point in points) or any(len(row) != len(JOINT_NAMES) for sample in values for row in sample):
            raise ValueError('Provide six values per field on every point, with no effort feedforward')
        derivatives = np.array(values)[:, :, order]
        self.positions = derivatives[:, 0, :]
        if not np.isfinite(derivatives).all() or np.any(self.positions < limits[:, 0] - 1e-8) or np.any(self.positions > limits[:, 1] + 1e-8):
            raise ValueError('Nonfinite or out-of-range waypoint')
        if self.times[0] > 0:
            start = np.zeros((1, len(fields), len(JOINT_NAMES)))
            start[0, 0] = current
            derivatives = np.concatenate([start, derivatives])
            self.times = np.insert(self.times, 0, 0.0)
            self.positions = derivatives[:, 0, :]
        elif np.max(np.abs(self.positions[0] - current)) > 0.01:
            raise ValueError('First waypoint does not match the current SR5 pose (0.01 rad)')
        self.duration = self.times[-1]
        if len(fields) > 1 and len(self.times) > 1:
            self.curve = BPoly.from_derivatives(self.times, derivatives)
            self.velocity_curve = self.curve.derivative()
        else:
            self.curve = None
            self.velocities = (
                np.gradient(self.positions, self.times, axis=0) if len(self.times) > 1
                else np.zeros_like(self.positions)
            )
        self.path_limit = position_tolerances(request.path_tolerance, 0.05)
        self.goal_limit = position_tolerances(request.goal_tolerance, 0.01)
        grace = seconds(request.goal_time_tolerance)
        if grace < 0:
            raise ValueError('goal_time_tolerance must be nonnegative')
        self.grace = grace or 1.0

    def sample(self, t):
        if t >= self.duration:
            return self.positions[-1], np.zeros(len(JOINT_NAMES))
        if self.curve is not None:
            return self.curve(t), self.velocity_curve(t)
        q = [np.interp(t, self.times, row) for row in self.positions.T]
        v = [np.interp(t, self.times, row) for row in self.velocities.T]
        return np.array(q), np.array(v)


class Recorder:
    """Measure the simulated robot against the Cartesian weld path at every physics step."""

    def __init__(self, sim, case, disturbance):
        source, _ = CASES[case]
        self.sim, self.case, self.disturbance = sim, case, disturbance
        self.targets = np.loadtxt(source / 'generated/targets.csv', delimiter=',', skiprows=1)
        self.window = json.loads((source / 'generated/scene.json').read_text()).get('weld_window_s')
        self.reference_fk = mujoco.MjData(sim.model)
        self.ranges = np.array([joint.range for joint in sim.joints])
        self.rows = []
        self.peak = np.zeros(len(JOINT_NAMES))
        self.saturated = self.contacts = self.out_of_range = 0
        self.jacobian = np.zeros((3, sim.model.nv))

    def add(self, t, q, tau, contact):
        sim = self.sim
        d = sim.data
        actual = d.qpos[sim.qadr].copy()
        tcp = d.site_xpos[sim.tcp].copy()
        target = np.array([np.interp(t, self.targets[:, 0], column) for column in self.targets[:, 1:].T])
        rotation = np.zeros(9)
        mujoco.mju_quat2Mat(rotation, target[[6, 3, 4, 5]] / np.linalg.norm(target[3:]))
        relative = rotation.reshape(3, 3).T @ d.site_xmat[sim.tcp].reshape(3, 3)
        axis = np.array([relative[2, 1] - relative[1, 2], relative[0, 2] - relative[2, 0], relative[1, 0] - relative[0, 1]])
        angle = np.arctan2(np.linalg.norm(axis), np.trace(relative) - 1)
        self.reference_fk.qpos[sim.qadr] = q
        mujoco.mj_kinematics(sim.model, self.reference_fk)
        mujoco.mj_jacSite(sim.model, d, self.jacobian, None, sim.tcp)
        velocity = self.jacobian[:, sim.dadr] @ d.qvel[sim.dadr]
        self.peak = np.maximum(self.peak, np.abs(d.ctrl))
        self.saturated += bool(np.any(np.abs(tau) > sim.limits))
        self.contacts += bool(contact)
        self.out_of_range += bool(np.any(actual < self.ranges[:, 0] - 1e-6) or np.any(actual > self.ranges[:, 1] + 1e-6))
        self.rows.append(np.r_[
            t, q, actual, d.ctrl, tcp, np.linalg.norm(tcp - target[:3]),
            np.linalg.norm(tcp - self.reference_fk.site_xpos[sim.tcp]), angle, np.linalg.norm(velocity),
        ])

    def save(self, waypoints):
        data = np.array(self.rows)
        t, q, actual = data[:, 0], data[:, 1:7], data[:, 7:13]
        path_mm, tracking_mm, angle, speed = 1e3 * data[:, 22], 1e3 * data[:, 23], np.rad2deg(data[:, 24]), 1e3 * data[:, 25]
        report = {
            'case': self.case, 'pipeline': 'MoveIt 2/KDL -> ROS 2 FollowJointTrajectory -> MuJoCo',
            'mujoco_version': mujoco.__version__, 'waypoints': waypoints, 'simulated_s': float(t[-1]),
            'physics_steps': len(t), 'timestep_s': float(self.sim.model.opt.timestep),
            'disturbance': f'10 N on the torch along world X, t={KICK[0]:g}..{KICK[1]:g} s' if self.disturbance else None,
            'max_tcp_error_to_weld_path_mm': float(path_mm.max()),
            'rms_tcp_error_to_weld_path_mm': float(np.sqrt(np.mean(path_mm**2))),
            'final_tcp_error_to_weld_path_mm': float(path_mm[-1]),
            'max_tcp_error_to_commanded_joints_mm': float(tracking_mm.max()),
            'max_joint_error_deg': float(np.rad2deg(np.abs(q - actual).max())),
            'max_orientation_error_deg': float(angle.max()),
            'peak_torque_Nm': self.peak.tolist(), 'torque_limits_Nm': self.sim.limits.tolist(),
            'saturated_steps': self.saturated, 'joint_limit_violation_steps': self.out_of_range,
            'robot_contact_steps': self.contacts,
        }
        if self.window:  # một khoảng [đầu, cuối], hoặc nhiều khoảng khi đường hàn có nhiều cạnh
            weld = np.any([(t >= a) & (t <= b) for a, b in np.reshape(self.window, (-1, 2))], axis=0)
            report['weld_window_s'] = self.window
            report['weld_max_tcp_error_mm'] = float(path_mm[weld].max())
            report['weld_rms_tcp_error_mm'] = float(np.sqrt(np.mean(path_mm[weld]**2)))
            report['weld_speed_range_mm_s'] = [float(speed[weld].min()), float(speed[weld].max())]
        if self.disturbance:
            late = t[(t > KICK[1]) & (path_mm > 0.1)]
            report['recovery_below_0_1_mm_s'] = float(late.max() - KICK[1]) if late.size else 0.0
        RESULTS.mkdir(exist_ok=True)
        name = f'ros_{self.case}' + ('_disturbance' if self.disturbance else '')
        (RESULTS / f'{name}_summary.json').write_text(json.dumps(report, indent=2))
        header = ['time_s'] + [f'{prefix}{i}' for prefix in ('qref_rad_', 'q_rad_', 'torque_Nm_') for i in range(1, 7)]
        header += ['tcp_x_m', 'tcp_y_m', 'tcp_z_m', 'tcp_error_path_m', 'tcp_error_joints_m', 'orientation_error_rad', 'tcp_speed_m_s']
        np.savetxt(RESULTS / f'{name}.csv', data[::10], delimiter=',', header=','.join(header), comments='', fmt='%.10g')
        lines = [
            '', f'KẾT QUẢ ĐƯỜNG CHỮ {self.case} (MoveIt 2 -> ROS 2 -> MuJoCo)' + (', có lực nhiễu 10 N' if self.disturbance else ''),
            f'  Thời gian mô phỏng, số bước          {t[-1]:.3f} s, {len(t)}',
            f'  Sai số TCP so với đường hàn đặt      lớn nhất {path_mm.max():.6f} mm, RMS {report["rms_tcp_error_to_weld_path_mm"]:.6f} mm, cuối {path_mm[-1]:.6f} mm',
            f'  Sai số TCP so với góc khớp đặt       lớn nhất {tracking_mm.max():.6f} mm',
            f'  Sai số góc khớp lớn nhất             {report["max_joint_error_deg"]:.6f} độ',
            f'  Sai số hướng mỏ lớn nhất             {angle.max():.6f} độ',
            '  Mômen đỉnh khớp 1-6 (N.m)            ' + ' / '.join(f'{x:.3f}' for x in self.peak),
            f'  Bước bão hòa / vượt khớp / va chạm   {self.saturated} / {self.out_of_range} / {self.contacts}',
        ]
        if self.window:
            low, high = report['weld_speed_range_mm_s']
            lines.insert(4, f'  Riêng trên đường hàn                 lớn nhất {report["weld_max_tcp_error_mm"]:.6f} mm, tốc độ {low:.4f} đến {high:.4f} mm/s')
        if self.disturbance:
            lines.append(f'  Sai số về dưới 0.1 mm sau khi thôi lực {report["recovery_below_0_1_mm_s"]:.3f} s')
        print('\n'.join([*lines, f'  Đã ghi results/{name}_summary.json và results/{name}.csv', '']), flush=True)


@dataclass
class Execution:
    goal: object
    future: Future
    started: float
    steps: int = 0
    max_joint_error: float = 0.0
    max_tcp_error: float = 0.0
    contact_steps: int = 0
    recorder: Recorder | None = None


class Bridge(Node):
    def __init__(self, start_pose, case='V', disturbance=False):
        super().__init__('sr5_mujoco')
        self.case, self.disturbance = case, disturbance
        self.physics = Physics(CASES[case][1])
        self.desired_fk = mujoco.MjData(self.physics.model)
        self.limits = np.array([joint.range for joint in self.physics.joints])
        if np.any(start_pose < self.limits[:, 0] - 1e-8) or np.any(start_pose > self.limits[:, 1] + 1e-8):
            raise ValueError('Initial pose outside the SR5 joint limits')
        self.physics.reset_pose(start_pose)
        self.hold = start_pose.copy()
        self.reference = None
        self.execution = None
        self.publisher = self.create_publisher(JointState, 'joint_states', 10)
        self.server = ActionServer(
            self, FollowJointTrajectory, ACTION, execute_callback=self.execute,
            goal_callback=self.accept, cancel_callback=lambda _: CancelResponse.ACCEPT,
        )
        self.get_logger().info(f'Ready on {ACTION}; waiting for a ROS 2 trajectory')

    def accept(self, request):
        if self.reference is not None:
            return GoalResponse.REJECT
        try:
            current = self.physics.data.qpos[self.physics.qadr]
            self.reference = Reference(request, current, self.limits)
        except ValueError as error:
            self.get_logger().warning(f'Rejected trajectory: {error}')
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    async def execute(self, goal):
        self.execution = Execution(
            goal, Future(executor=self.executor), self.physics.data.time,
            recorder=Recorder(self.physics, self.case, self.disturbance),
        )
        code, message, canceled = await self.execution.future
        if canceled:
            goal.canceled()
        elif code == RESULT.SUCCESSFUL:
            goal.succeed()
        else:
            goal.abort()
        self.reference = self.execution = None
        return RESULT(error_code=code, error_string=message)

    def step(self):
        sim = self.physics
        run = self.execution
        if run is None or run.future.done():
            sim.step_reference(self.hold, np.zeros(len(JOINT_NAMES)))
            return
        q_actual = sim.data.qpos[sim.qadr]
        if run.goal.is_cancel_requested:
            self.hold = q_actual
            run.future.set_result((RESULT.SUCCESSFUL, 'Canceled; holding measured pose', True))
            return
        t = sim.data.time - run.started
        q, v = self.reference.sample(t)
        if np.any(q < self.limits[:, 0] - 1e-8) or np.any(q > self.limits[:, 1] + 1e-8):
            self.hold = q_actual
            run.future.set_result((RESULT.INVALID_GOAL, 'Interpolated position outside joint limits', False))
            return
        tau = sim.step_reference(q, v, disturb=self.disturbance and KICK[0] <= t < KICK[1])
        t = sim.data.time - run.started
        q, _ = self.reference.sample(t)
        actual = sim.data.qpos[sim.qadr]
        error = np.abs(q - actual)
        if not np.isfinite(actual).all():
            raise RuntimeError('MuJoCo produced a nonfinite joint state')
        run.steps += 1
        run.max_joint_error = max(run.max_joint_error, float(error.max()))
        contact = bool(sim.contact_stats()[0])
        run.contact_steps += contact
        run.recorder.add(min(t, self.reference.duration), q, tau, contact)
        if run.steps % 10 == 0:
            self.desired_fk.qpos[sim.qadr] = q
            mujoco.mj_fwdPosition(sim.model, self.desired_fk)
            distance = np.linalg.norm(self.desired_fk.site_xpos[sim.tcp] - sim.data.site_xpos[sim.tcp])
            run.max_tcp_error = max(run.max_tcp_error, float(distance))
        if t < self.reference.duration:
            if np.any(error > self.reference.path_limit):
                self.hold = actual
                run.future.set_result((RESULT.PATH_TOLERANCE_VIOLATED, 'Joint tracking error exceeded path tolerance', False))
            return
        if np.all(error <= self.reference.goal_limit):
            self.hold = q.copy()
            run.recorder.save(len(run.goal.request.trajectory.points))
            message = (
                f'{run.steps} physics steps, max joint error {np.rad2deg(run.max_joint_error):.6f} deg, '
                f'max sampled TCP tracking error {1000 * run.max_tcp_error:.6f} mm, '
                f'robot contact steps {run.contact_steps}'
            )
            run.future.set_result((RESULT.SUCCESSFUL, message, False))
        elif t >= self.reference.duration + self.reference.grace:
            self.hold = actual
            run.future.set_result((RESULT.GOAL_TOLERANCE_VIOLATED, 'Final pose outside goal tolerance', False))

    def publish(self):
        state = JointState()
        state.header.stamp = self.get_clock().now().to_msg()
        state.name = list(JOINT_NAMES)
        state.position = self.physics.data.qpos[self.physics.qadr].tolist()
        state.velocity = self.physics.data.qvel[self.physics.dadr].tolist()
        self.publisher.publish(state)
        run = self.execution
        if run is None or run.future.done():
            return
        t = self.physics.data.time - run.started
        q, v = self.reference.sample(t)
        feedback = FollowJointTrajectory.Feedback()
        feedback.header = state.header
        feedback.joint_names = state.name
        stamp = duration_message(t)
        feedback.desired = JointTrajectoryPoint(positions=q.tolist(), velocities=v.tolist(), time_from_start=stamp)
        feedback.actual = JointTrajectoryPoint(positions=state.position, velocities=state.velocity, time_from_start=stamp)
        feedback.error = JointTrajectoryPoint(
            positions=(q - state.position).tolist(), velocities=(v - state.velocity).tolist(), time_from_start=stamp
        )
        run.goal.publish_feedback(feedback)


def serve(args):
    initial = load_csv(args.initial_from)[0, 1:]
    node = Bridge(initial, args.case, args.disturbance)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    sim = node.physics
    viewer = None
    try:
        if args.view:
            from mujoco.viewer import launch_passive
            viewer = launch_passive(sim.model, sim.data)
            viewer.cam.lookat[:] = [0.30, 0, 0.38]
            viewer.cam.distance, viewer.cam.azimuth, viewer.cam.elevation = 1.65, 135, -28
            viewer.opt.geomgroup[3] = 0
        step_s = sim.model.opt.timestep
        steps_per_update = max(1, round(args.rate / (50 * step_s)))
        update_s = steps_per_update * step_s / args.rate
        while rclpy.ok() and (viewer is None or viewer.is_running()):
            start = monotonic()
            executor.spin_once(timeout_sec=0)
            for _ in range(steps_per_update):
                node.step()
            node.publish()
            if viewer is not None:
                viewer.sync()
            sleep(max(0.0, update_s - (monotonic() - start)))
    finally:
        if viewer is not None:
            viewer.close()
        node.server.destroy()
        executor.remove_node(node)
        executor.shutdown()
        node.destroy_node()


def send(path, timeout):
    samples = load_csv(path)
    trajectory = JointTrajectory(joint_names=list(JOINT_NAMES))
    trajectory.points = [
        JointTrajectoryPoint(positions=row[1:].tolist(), time_from_start=duration_message(row[0]))
        for row in samples
    ]
    node = Node('sr5_moveit_trajectory_client')
    client = ActionClient(node, FollowJointTrajectory, ACTION)
    try:
        if not client.wait_for_server(timeout_sec=15):
            raise RuntimeError(f'Action server unavailable: {ACTION}')
        response = client.send_goal_async(FollowJointTrajectory.Goal(trajectory=trajectory))
        rclpy.spin_until_future_complete(node, response, timeout_sec=10)
        handle = response.result()
        if handle is None or not handle.accepted:
            raise RuntimeError('Trajectory rejected; check the server log')
        node.get_logger().info(f'Accepted {len(samples)} MoveIt waypoints over {samples[-1, 0]:.3f} s')
        result = handle.get_result_async()
        rclpy.spin_until_future_complete(node, result, timeout_sec=timeout)
        reply = result.result()
        if reply is None:
            cancel = handle.cancel_goal_async()
            rclpy.spin_until_future_complete(node, cancel, timeout_sec=3)
            raise RuntimeError('Execution timed out; requested cancellation')
        if reply.status != GoalStatus.STATUS_SUCCEEDED or reply.result.error_code != RESULT.SUCCESSFUL:
            raise RuntimeError(f'Execution failed ({reply.status}, {reply.result.error_code}): {reply.result.error_string}')
        print(f'SUCCESS: {reply.result.error_string}', flush=True)
    finally:
        client.destroy()
        node.destroy_node()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest='command', required=True)
    server = commands.add_parser('serve')
    server.add_argument('--case', choices=CASES, default='V')
    server.add_argument('--disturbance', action='store_true', help='push the torch with 10 N at t=10..10.5 s')
    server.add_argument('--initial-from', type=Path)
    server.add_argument('--view', action='store_true')
    server.add_argument('--rate', type=float, default=1.0)
    client = commands.add_parser('send')
    client.add_argument('--case', choices=CASES, default='V')
    client.add_argument('--trajectory', type=Path)
    client.add_argument('--timeout', type=float)
    args = parser.parse_args()
    if args.command == 'serve' and (not np.isfinite(args.rate) or args.rate <= 0):
        parser.error('--rate must be finite and positive')
    if args.command == 'send' and args.timeout is not None and (not np.isfinite(args.timeout) or args.timeout <= 0):
        parser.error('--timeout must be finite and positive')
    default_csv = CASES[args.case][0] / 'results/trajectory.csv'
    rclpy.init(args=[])
    try:
        if args.command == 'serve':
            args.initial_from = args.initial_from or default_csv
            serve(args)
        else:
            send(args.trajectory or default_csv, args.timeout)
    except (KeyboardInterrupt, ExternalShutdownException):
        return 130
    except (OSError, ValueError, RuntimeError) as error:
        parser.exit(1, f'{error}\n')
    finally:
        rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
