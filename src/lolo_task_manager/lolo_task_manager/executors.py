"""Runs one task as an action goal, without blocking: Nav2, dock_pallet, charge_dock and undock."""
import time

from action_msgs.msg import GoalStatus
from lolo_interfaces.action import ChargeDock, DockPallet
from nav2_msgs.action import NavigateToPose, UndockRobot
from rclpy.action import ActionClient

from .model import Outcome


class ActionExecutor:

    def __init__(self, node, stations):
        self.node = node
        self.nav = ActionClient(node, NavigateToPose, 'navigate_to_pose')
        self.pallet = ActionClient(node, DockPallet, 'dock_pallet')
        self.charge = ActionClient(node, ChargeDock, 'charge_dock')
        self.undock = {s['undock_action']: ActionClient(node, UndockRobot, s['undock_action'])
                       for s in stations.values()}
        self.goal = None            # state of the running goal
        self.seen = 0.0             # last wall time the server of the running goal was there

    def _build(self, kind, task, station):
        if kind == 'undock':
            return self.undock[station['undock_action']], UndockRobot.Goal(dock_type=station['dock_type'])
        if task.type == 'goto':
            goal = NavigateToPose.Goal()
            frame, x, y, qz, qw = task.pose
            goal.pose.header.frame_id = frame
            goal.pose.pose.position.x, goal.pose.pose.position.y = x, y
            goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = qz, qw
            return self.nav, goal
        if task.type == 'charge':
            return self.charge, ChargeDock.Goal(dock_id=task.dock_id, skip_navigation=False, max_retries=-1)
        return self.pallet, DockPallet.Goal(dock_id=task.dock_id)

    def start(self, kind, task, station, on_step, on_done):
        client, goal = self._build(kind, task, station)
        if not client.server_is_ready():
            on_done(Outcome('rejected', message='the action server is not available: nothing was moved'))
            return
        run = self.goal = {'handle': None, 'cancel': False, 'client': client, 'done': on_done}
        self.seen = time.monotonic()

        def feedback(message):
            on_step(str(getattr(message.feedback, 'state', '')))

        def accepted(future):
            try:
                handle = future.result()
            except Exception as error:      # the server went away
                on_done(Outcome('lost', message=str(error)))
                return
            if not handle.accepted:
                on_done(Outcome('rejected', message='the goal was rejected: nothing was moved'))
                return
            run['handle'] = handle
            handle.get_result_async().add_done_callback(finished)
            if run['cancel']:               # cancel arrived before the acceptance
                handle.cancel_goal_async()

        def finished(future):
            run['done'] = None
            try:
                response = future.result()
                result = response.result
            except Exception as error:
                on_done(Outcome('lost', message=str(error)))
                return
            success = response.status == GoalStatus.STATUS_SUCCEEDED and getattr(result, 'success', True)
            step = str(getattr(result, 'state', ''))        # dock_pallet and charge_dock: where it stopped
            message = str(getattr(result, 'message', '') or getattr(result, 'error_msg', ''))
            on_done(Outcome('ok' if success else 'failed', step, message))

        client.send_goal_async(goal, feedback_callback=feedback).add_done_callback(accepted)

    def check(self):
        """Report a running goal as lost when its server has gone: its result would never come."""
        run = self.goal
        if not run or run['done'] is None:
            return
        if run['client'].server_is_ready():
            self.seen = time.monotonic()
        elif time.monotonic() - self.seen > 10.0:
            done, run['done'] = run['done'], None
            done(Outcome('lost', message='the action server disappeared: check the robot'))

    def cancel(self):
        if not self.goal:
            return
        self.goal['cancel'] = True
        if self.goal['handle'] is not None:
            self.goal['handle'].cancel_goal_async()
