# ROS 2 Python Node to Arm the Virtual Spacecraft Simulation on selected robots (default: every robot found)
#
# All-or-nothing: waits until every requested arm service is discovered, then fires all arm calls in the same
# instant and retries per robot until each accepts. A refusal ("No fresh localization odometry") is retried after
# RETRY_SEC; a lost reply (seen under WiFi load) is re-sent after REPLY_TIMEOUT_SEC.

import argparse
import re
import sys
import time

import rclpy
import rclpy.utilities
from rclpy.node import Node
from std_srvs.srv import Trigger

DISCOVERY_TIMEOUT_SEC = 120.0  # measured 9-19 s on a quiet graph, but >30 s on the loaded 3-robot HIL WiFi
DISCOVERY_SETTLE_SEC = 5.0    # auto mode: robot set unchanged this long = everyone found
ARM_TIMEOUT_SEC = 60.0
REPLY_TIMEOUT_SEC = 5.0
RETRY_SEC = 1.0
ARM_SERVICE = re.compile(r'^/RM(\d+)/virtual_spacecraft/arm$')


def discover(node):
    """Robot indices whose arm service is in the graph, once that set has stopped growing."""
    start, found, since = time.monotonic(), set(), time.monotonic()
    while time.monotonic() - start < DISCOVERY_TIMEOUT_SEC:
        rclpy.spin_once(node, timeout_sec=0.2)
        now = {int(m[1]) for n, _ in node.get_service_names_and_types() if (m := ARM_SERVICE.match(n))}
        if now != found: found, since = now, time.monotonic()
        elif found and time.monotonic() - since >= DISCOVERY_SETTLE_SEC: break
    return sorted(found)


def arm_all(node, robots):
    log = node.get_logger()
    clients = {f'RM{i}': node.create_client(Trigger, f'/RM{i}/virtual_spacecraft/arm') for i in robots}
    start = time.monotonic()
    while time.monotonic() - start < DISCOVERY_TIMEOUT_SEC and not all(c.service_is_ready() for c in clients.values()):
        rclpy.spin_once(node, timeout_sec=0.1)
    missing = [r for r, c in clients.items() if not c.service_is_ready()]
    if missing:
        log.error(f"Arm service not discovered within {DISCOVERY_TIMEOUT_SEC:.0f}s on {', '.join(missing)} "
                  f"(node most likely not running): arming none")
        return False
    log.info(f"All {len(clients)} arm services ready after {time.monotonic() - start:.1f}s, arming {', '.join(clients)}")

    pending, futures, sent, last_msg = set(clients), {}, {}, {}
    start = time.monotonic()
    while pending and time.monotonic() - start < ARM_TIMEOUT_SEC:
        now = time.monotonic()
        for r in sorted(pending):
            f = futures.get(r)
            if f is not None and f.done():
                res, futures[r] = f.result(), None
                if res is not None and res.success:
                    pending.discard(r)
                    log.info(f"Armed {r} at +{now - start:.2f}s: {res.message}")
                elif (msg := res.message if res is not None else 'no result') != last_msg.get(r):
                    last_msg[r] = msg
                    log.warning(f"{r} refused arm: {msg} (retrying)")
            elif f is None and now - sent.get(r, -RETRY_SEC) >= RETRY_SEC or f is not None and now - sent[r] > REPLY_TIMEOUT_SEC:
                futures[r], sent[r] = clients[r].call_async(Trigger.Request()), now  # first call, retry, or lost reply
        rclpy.spin_once(node, timeout_sec=0.02)
    if pending:
        log.error(f"Not armed after {ARM_TIMEOUT_SEC:.0f}s: {', '.join(sorted(pending))} "
                  f"(armed: {', '.join(sorted(set(clients) - pending)) or 'none'})")
    return not pending


def main(args=None):
    rclpy.init(args=args)
    parser = argparse.ArgumentParser(description='Arm the virtual spacecraft simulation on one or more robots.')
    parser.add_argument('robots', nargs='*', type=int,
                        help="Robot indices to arm, e.g. '4' or '4 5 6' (all must be up). Default: every robot found.")
    robots = parser.parse_args(rclpy.utilities.remove_ros_args(args=args)[1:]).robots
    node = Node('arm_all_node')
    try:
        if not robots:
            robots = discover(node)
            node.get_logger().info(f"Found {', '.join(f'RM{i}' for i in robots) or 'no robots'}")
        ok = bool(robots) and arm_all(node, robots)
    finally:
        node.destroy_node()
        rclpy.shutdown()
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
