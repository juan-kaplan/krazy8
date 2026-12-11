"""Land a drone the way the lab does after streaming: notify_setpoints_stop first, then land."""

import threading

from crazyflie_interfaces.srv import Land, NotifySetpointsStop
from rclpy.duration import Duration


def land_drone(node, land_client, notify_client, height, duration, remain_valid_millisecs, notify_wait):
    """Send `land` (to `height`, absolute, over `duration` s). With a `notify_client` (the drone was streaming) send
    notify first and land when it answers, or after `notify_wait` s if it does not: a landing is never held back."""
    request = Land.Request(height=height, duration=Duration(seconds=duration).to_msg())
    if notify_client is None:
        land_client.call_async(request)
        return
    lock, sent = threading.Lock(), [False]
    timer = []

    def land(*_):
        with lock:
            if sent[0]:
                return
            sent[0] = True
        land_client.call_async(request)
        if timer:
            node.destroy_timer(timer[0])

    notify_client.call_async(NotifySetpointsStop.Request(remain_valid_millisecs=remain_valid_millisecs)
                             ).add_done_callback(land)
    timer.append(node.create_timer(notify_wait, land))
