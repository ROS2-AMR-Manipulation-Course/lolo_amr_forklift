#!/usr/bin/env python3
"""Open the Gazebo window after the simulated sensors exist.

Why: Gazebo tags a sensor with its topic only after the renderer has created
it. A window that is still loading can miss that update, and "Visualize lidar"
then draws the rays at the world origin. A window opened later gets the tag in
its first copy of the world.

This script also stops the server when the window closes. The server was started
without a window, so closing the window does not end it, and launch signals do
not reliably reach the server process behind the "gz" command.

Usage: open_gui_when_ready.py <verbosity>
"""
import signal
import subprocess
import sys
import time

from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.empty_pb2 import Empty
from gz.msgs10.serialized_map_pb2 import SerializedStepMap
from gz.msgs10.server_control_pb2 import ServerControl
from gz.msgs10.stringmsg_v_pb2 import StringMsg_V
from gz.transport13 import Node

SENSOR_TOPIC = b'lolo/lidar_nav'    # in every sensor profile
LIMIT = 180.0                       # s of wall time; the window then opens anyway


def sensors_ready(node):
    ok, worlds = node.request('/gazebo/worlds', Empty(), Empty, StringMsg_V, 2000)
    if not ok or not worlds.data:
        return False
    ok, reply = node.request(f'/world/{worlds.data[0]}/state', Empty(), Empty, SerializedStepMap, 5000)
    # Only the topic tag component holds exactly this value
    return ok and any(component.component == SENSOR_TOPIC
                      for entity in reply.state.entities.values()
                      for component in entity.components.values())


def stop_server(node):
    """Ask the Gazebo server of this GZ_PARTITION to stop."""
    ok, reply = node.request('/server_control', ServerControl(stop=True), ServerControl, Boolean, 3000)
    print('Gazebo server asked to stop' if ok and reply.data else
          'Gazebo server did not answer the stop request (it may have stopped already)', flush=True)


def wait_for_sensors(node):
    start = time.monotonic()
    print('Waiting for the sensors before opening the Gazebo window ...', flush=True)
    while not sensors_ready(node):
        if time.monotonic() - start > LIMIT:
            print(f'WARNING: sensors not seen after {LIMIT:.0f} s; opening the window anyway. '
                  '"Visualize lidar" may draw at the world origin.', flush=True)
            return
        time.sleep(1.0)
    print(f'Sensors ready after {time.monotonic() - start:.0f} s; opening the Gazebo window', flush=True)


def main():
    verbosity = sys.argv[1] if len(sys.argv) > 1 else '2'
    node = Node()
    window = None

    def interrupted(signum, _frame):
        if window is None:
            raise KeyboardInterrupt
        window.send_signal(signum)      # the wait below then returns

    signal.signal(signal.SIGINT, interrupted)
    signal.signal(signal.SIGTERM, interrupted)
    try:
        wait_for_sensors(node)
        window = subprocess.Popen(['gz', 'sim', '-g', '-v', verbosity])
        window.wait()
    except KeyboardInterrupt:
        pass
    finally:
        stop_server(node)


if __name__ == '__main__':
    main()
