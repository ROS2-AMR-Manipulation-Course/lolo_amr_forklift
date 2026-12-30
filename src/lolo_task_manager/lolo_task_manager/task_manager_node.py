#!/usr/bin/env python3
"""LOLO task manager (docs/12_TASK_MANAGER.md). Simulation. Not a safety function.

Services  task_manager/submit_mission (SubmitMission), task_manager/control_mission (ControlMission)
Topic     task_manager/status (MissionStatus, reliable, transient local; on every change and at 1 Hz)
It only sends goals to action servers that exist; it adds no motion code. The load state starts UNKNOWN:
nothing runs until the operator confirms it.
"""
import rclpy
from lolo_interfaces.msg import MissionStatus
from lolo_interfaces.srv import ControlMission, SubmitMission
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from . import model as m
from .core import TaskManagerCore
from .executors import ActionExecutor


def task_from_message(spec):
    pose = None
    if spec.type == 'goto':
        p, q = spec.pose.pose.position, spec.pose.pose.orientation
        pose = (spec.pose.header.frame_id, p.x, p.y, q.z, q.w)
    return m.Task(spec.type, spec.dock_id, pose)


class TaskManagerNode(Node):

    def __init__(self):
        super().__init__('task_manager')
        stations = {}
        for name in self.declare_parameter('charge_stations', ['charging_station_front']).value:
            stations[name] = {
                'undock_action': self.declare_parameter(f'station.{name}.undock_action', 'undock_robot_front').value,
                'dock_type': self.declare_parameter(f'station.{name}.dock_type', 'charging_front').value}
        limits = {name: self.declare_parameter(f'time_limit.{name}', default).value
                  for name, default in (('goto', 0.0), ('pick', 0.0), ('drop', 0.0),
                                        ('charge', 0.0), ('undock', 150.0))}
        cancel_timeout = self.declare_parameter('cancel_timeout', 30.0).value
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.status_publisher = self.create_publisher(MissionStatus, 'task_manager/status', qos)
        self.sequence = 0
        self.core = None
        executor = ActionExecutor(self, stations)
        self.core = TaskManagerCore(executor, stations, limits, cancel_timeout,
                                    clock=lambda: self.get_clock().now().nanoseconds * 1e-9,
                                    on_change=self.publish_status)
        self.create_service(SubmitMission, 'task_manager/submit_mission', self.on_submit)
        self.create_service(ControlMission, 'task_manager/control_mission', self.on_control)
        self.create_timer(0.2, self.core.tick)
        self.create_timer(1.0, executor.check)
        self.create_timer(1.0, self.publish_status)
        self.publish_status()
        self.get_logger().info('task manager ready; load state UNKNOWN until confirmed')

    def publish_status(self):
        if self.core is None:
            return
        values = self.core.snapshot()
        self.sequence += 1
        message = MissionStatus(sequence=self.sequence, **values)
        message.stamp = self.get_clock().now().to_msg()
        self.status_publisher.publish(message)
        key = (values['manager_state'], values['load_state'], values['message'])
        if key != getattr(self, 'logged', None):
            self.logged = key
            self.get_logger().info(f'{key[0]} load {key[1]}: {key[2]}')

    def on_submit(self, request, response):
        tasks = [task_from_message(spec) for spec in request.tasks]
        response.accepted, response.mission_id, response.message = self.core.submit(tasks)
        return response

    def on_control(self, request, response):
        command = request.command
        if command == ControlMission.Request.CANCEL:
            result = self.core.cancel(request.mission_id)
        elif command == ControlMission.Request.RESET_HOLD:
            result = self.core.reset_hold()
        elif command == ControlMission.Request.CONFIRM_EMPTY:
            result = self.core.confirm_load(m.EMPTY)
        elif command == ControlMission.Request.CONFIRM_LOADED:
            result = self.core.confirm_load(m.LOADED)
        else:
            result = (False, f'unknown command {command}')
        response.success, response.message = result
        return response


def main():
    rclpy.init()
    node = TaskManagerNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
