#!/usr/bin/env python3
"""Give Ratangga a mission while it runs, and follow how it goes.

    ros2 run claude_ros mission "Go to the kitchen"    # one mission; exits when it ends
    ros2 run claude_ros mission                        # type missions one after another
    ros2 run claude_ros mission stop                   # stop and stand still

Publishes the mission on /claude/mission and prints what Ratangga says, what it
remembers and how the mission ends (/claude/say, /claude/note, /claude/mission_status).
Ctrl+C stops the robot.
"""
import json
import sys
import threading
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String

from claude_ros.intent import mission_text

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=ReliabilityPolicy.RELIABLE)
PROMPT = 'Mission (or "stop", "quit")> '


class MissionClient(Node):
    def __init__(self):
        super().__init__('mission_cli')
        # Not latched (see claude_agent_node): send() waits for the agent instead.
        self._pub = self.create_publisher(String, '/claude/mission', 10)
        self.create_subscription(String, '/claude/mission_status', self._status_cb, LATCHED)
        self.create_subscription(String, '/claude/say', self._say_cb, 10)
        self.create_subscription(String, '/claude/note', self._note_cb, 10)
        self.sent = None                # the mission we sent, until its status is seen
        self.ended = threading.Event()  # the mission we sent is done, impossible or stopped

    def send(self, text: str, wait_s: float = 5.0) -> bool:
        """Publish a mission; False if no agent is listening."""
        deadline = time.monotonic() + wait_s
        while self._pub.get_subscription_count() == 0 and time.monotonic() < deadline:
            time.sleep(0.1)
        if self._pub.get_subscription_count() and self.sent is None:
            time.sleep(0.5)             # first send: let the agent's side of the link finish
        if self._pub.get_subscription_count() == 0:
            print('Ratangga is not running (no claude_agent on /claude/mission). Start it '
                  'with: ros2 launch claude_ros robot.launch.py mission:=none')
            return False
        self.ended.clear()
        self.sent = mission_text(text)  # what the agent will report back ('' = stop)
        self._pub.publish(String(data=text))
        return True

    def _status_cb(self, msg: String):
        try:
            data = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        status, detail = data.get('status'), data.get('detail') or ''
        if self.sent is None or (data.get('mission') or '') != self.sent:
            return                      # the status of an earlier mission
        if status == 'working':
            print(f'  Ratangga is on it: {data["mission"]}')
            return
        label = {'done': 'Done', 'cannot': 'Could not do it',
                 'waiting': 'Stopped'}.get(status, status)
        print(f'  {label}: {detail}' if detail and status != 'waiting' else f'  {label}.')
        self.ended.set()

    def _say_cb(self, msg: String):
        print(f'  Ratangga says: "{msg.data}"')

    def _note_cb(self, msg: String):
        print(f'  Ratangga remembered: {msg.data}')


def main(args=None):
    sys.stdout.reconfigure(line_buffering=True)     # show each line at once, even in a log
    # Our own Ctrl+C handling: rclpy's would shut ROS down before we could send "stop".
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = MissionClient()
    spinner = threading.Thread(target=_spin, args=(node,), daemon=True)
    spinner.start()
    argv = rclpy.utilities.remove_ros_args(sys.argv)[1:]
    try:
        if argv:
            if node.send(' '.join(argv)):
                while not node.ended.wait(0.5):
                    pass
        else:
            print('Type a mission for Ratangga, e.g. "Explore the house" or "Find a ball".')
            while True:
                text = input(PROMPT).strip()
                if text.lower() in ('quit', 'exit', 'q'):
                    break
                if text:
                    node.send(text)
    except (KeyboardInterrupt, EOFError):
        if node.sent and not node.ended.is_set():   # a mission is running: stop it
            node.send('stop', wait_s=1.0)
            print('\n  Stopping Ratangga.')
            node.ended.wait(2.0)
    finally:
        if rclpy.ok():
            rclpy.shutdown()            # ends the spin thread first: no teardown under it
        spinner.join(timeout=2.0)
        node.destroy_node()


def _spin(node):
    try:
        rclpy.spin(node)
    except (ExternalShutdownException, Exception):
        pass


if __name__ == '__main__':
    main()
