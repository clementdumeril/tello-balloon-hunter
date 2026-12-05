"""A clock that never jumps. WSL's date clock (time.time, ROS time) steps back 1 to 2 s about every 30 s when the time
service corrects it (Dec 3). A node that measured its delays with it stopped for that long: no command, no failsafe.
Everything that decides in flight uses time.monotonic and these timers; the date clock is only for logs and stamps.
"""
import time

from rclpy.clock import Clock
from rclpy.clock_type import ClockType


def steady_timer(node, period, callback):
    """node.create_timer, but a step of the date clock does not stop it."""
    return node.create_timer(period, callback, clock=Clock(clock_type=ClockType.STEADY_TIME))


class SteadyTime:
    """Replaces the 'time' module inside djitellopy: after a backward step it sent no rc command until the clock had
    caught up, and time.sleep(negative) made 'land' raise an error."""
    sleep = staticmethod(time.sleep)
    time = staticmethod(time.monotonic)   # last: it hides the module in this class
