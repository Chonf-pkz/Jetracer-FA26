#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""ROS Melodic motor-only bridge for the camera lane trial."""
from __future__ import print_function

import argparse
import os
import select
import subprocess
import sys
import time

CMD_TOPIC = "/cmd_vel"
MOTOR_NODE = "/jetracer"
NODE = "smartcity_camera_lane_test"
LEGACY_SPEED_LIMIT = 0.15
R5_SPEED_LIMIT = 0.50
COMMAND_TIMEOUT_S = 0.55
PUBLISH_PERIOD_S = 0.05
CLOCK = getattr(time, "monotonic", time.time)


def only_motor(config):
    nodes = [node for node in config.nodes if node.name == "jetracer"
             and node.namespace.rstrip("/") == "" and node.package == "jetracer"]
    if len(nodes) != 1:
        raise RuntimeError("Expected one root /jetracer motor node in the installed slam.launch")
    config.nodes[:] = nodes
    # This session owns only the motor; don't launch test nodes from this file.
    config.tests[:] = []


def controller_names(master):
    publishers, subscribers, _ = master.getSystemState()
    return set(dict(publishers).get(CMD_TOPIC, ())), set(dict(subscribers).get(CMD_TOPIC, ()))


def pump_motion(rospy, master, send, owner_pid, fd, max_speed=LEGACY_SPEED_LIMIT):
    command, packet = (0., 0.), b""
    last_input = None
    next_check = CLOCK() + 1.
    started = False
    while not rospy.is_shutdown() and os.getppid() == owner_pid:
        readable, _, _ = select.select([fd], [], [], PUBLISH_PERIOD_S)
        if readable:
            chunk = os.read(fd, 4096)
            if not chunk:
                return
            lines = (packet + chunk).split(b"\n")
            packet = lines.pop()
            if len(packet) > 96:
                raise RuntimeError("Invalid motor packet")
            if lines:
                try:
                    speed, steer = map(float, lines[-1].split())
                except ValueError:
                    raise RuntimeError("Invalid motor velocity")
                if not (0 <= speed <= max_speed and -.45 <= steer <= .45):
                    raise RuntimeError("Velocity exceeds the camera trial limit")
                command = (speed, steer) if speed else (0., 0.)
                last_input = CLOCK()
                started |= bool(speed)
        now = CLOCK()
        if now >= next_check:
            publishers, subscribers = controller_names(master)
            if publishers - {"/" + NODE} or MOTOR_NODE not in subscribers:
                raise RuntimeError("The /cmd_vel publisher or motor subscriber changed")
            now = CLOCK()
            next_check = now + 1.
        fresh = last_input is not None and 0. <= now-last_input <= COMMAND_TIMEOUT_S
        send(*(command if fresh else (0., 0.)))
        if started and not fresh:
            raise RuntimeError("Camera motion commands expired")


def reverse_once(rospy, master, send, owner_pid, fd):
    """Accept exactly one operator token. The normal pump stays forward-only."""
    # os.times()[4] is elapsed real time on Linux with Python 2.7.
    clock = getattr(time, 'monotonic', lambda: os.times()[4])
    while not rospy.is_shutdown() and os.getppid() == owner_pid:
        if not select.select([fd], [], [], .10)[0]:
            continue
        token = os.read(fd, 64)
        if not token:
            return
        if token != b'REVERSE_ONCE\n':
            raise RuntimeError("Expected single reverse token")
        publishers, subscribers = controller_names(master)
        if publishers != {"/" + NODE} or MOTOR_NODE not in subscribers:
            raise RuntimeError("Motor ownership changed")
        until = clock() + .40
        try:
            while not rospy.is_shutdown() and os.getppid() == owner_pid and clock() < until:
                if select.select([fd], [], [], 0.)[0]:
                    return
                send(-.09, 0.)
                time.sleep(PUBLISH_PERIOD_S)
        finally:
            send(0., 0.)
        print("REVERSE STOPPED")
        sys.stdout.flush()
        return


def observe_odometry(rospy):
    """Best-effort motor log only. No odometry input to the camera controller."""
    try:
        from nav_msgs.msg import Odometry
        last = [0.]
        def record(msg):
            now = time.time()
            if 0 <= now-last[0] < .095:
                return
            last[0] = now
            p = msg.pose.pose
            print("R5_ODOM %.6f %.5f %.5f %.6f %.6f" % (
                now, p.position.x, p.position.y, p.orientation.z, p.orientation.w))
        return rospy.Subscriber('/odom_raw', Odometry, record, queue_size=1)
    except (ImportError, rospy.ROSException) as exc:
        print("No odom trace:", exc)
        return None


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--owner-pid", type=int, required=True)
    parser.add_argument("--max-speed", type=float, default=LEGACY_SPEED_LIMIT)
    parser.add_argument("--reverse-once", action="store_true")
    parser.add_argument("--trace-odom", action="store_true")
    args = parser.parse_args()
    if args.reverse_once and args.max_speed != .09:
        parser.error("Manual reverse pulse requires limit 0.09")
    if not 0 < args.max_speed <= R5_SPEED_LIMIT:
        parser.error("--max-speed must be positive and at most 0.50 m/s")
    if os.getppid() != args.owner_pid:
        parser.error("the camera process is no longer available")

    import rosgraph
    import roslaunch
    import rospy
    from geometry_msgs.msg import Twist

    launcher, publisher, core = None, None, None

    def send(linear, angular):
        msg = Twist()
        msg.linear.x, msg.angular.z = linear, angular
        publisher.publish(msg)

    try:
        if not rosgraph.is_master_online():
            core = subprocess.Popen(["roscore"])
            deadline = CLOCK() + 7.
            while not rosgraph.is_master_online():
                if core.poll() is not None or CLOCK() >= deadline or os.getppid() != args.owner_pid:
                    raise RuntimeError("ROS master failed to start")
                time.sleep(.10)
        rospy.init_node(NODE)
        master = rosgraph.Master("/" + NODE)
        publishers, subscribers = controller_names(master)
        if publishers:
            raise RuntimeError("Another node already publishes /cmd_vel: {}".format(", ".join(sorted(publishers))))
        if MOTOR_NODE not in subscribers:
            launch = roslaunch.rlutil.resolve_launch_arguments(["jetracer", "slam.launch"])[0]
            run_id = roslaunch.rlutil.get_or_generate_uuid(None, False)
            roslaunch.configure_logging(run_id)
            launcher = roslaunch.parent.ROSLaunchParent(run_id, [launch])
            launcher.config = roslaunch.config.load_config_default([launch], launcher.port)
            only_motor(launcher.config)
            launcher.start()
        deadline = CLOCK() + 6.0
        while not rospy.is_shutdown() and os.getppid() == args.owner_pid:
            publishers, subscribers = controller_names(master)
            if publishers:
                raise RuntimeError("Another /cmd_vel publisher is active")
            if MOTOR_NODE in subscribers:
                break
            if CLOCK() >= deadline:
                raise RuntimeError("The /jetracer motor node did not subscribe to /cmd_vel")
            time.sleep(0.10)
        else:
            return 0

        publisher = rospy.Publisher(CMD_TOPIC, Twist, queue_size=1, tcp_nodelay=True)
        send(0.0, 0.0)
        odometry = observe_odometry(rospy) if args.trace_odom and not args.reverse_once else None
        print("CAMERA MOTOR READY")
        sys.stdout.flush()
        if args.reverse_once:
            reverse_once(rospy, master, send, args.owner_pid, sys.stdin.fileno())
        else:
            pump_motion(rospy, master, send, args.owner_pid, sys.stdin.fileno(), args.max_speed)
        return 0
    except (IOError, RuntimeError, roslaunch.RLException, rospy.ROSException) as exc:
        print("Camera motor stopped: {}".format(exc), file=sys.stderr)
        return 1
    finally:
        if publisher is not None:
            try:
                send(0.0, 0.0)
                time.sleep(0.10)
            except rospy.ROSException:
                pass
        if launcher is not None:
            launcher.shutdown()
        if core is not None and core.poll() is None:
            core.terminate()
            core.wait()


if __name__ == "__main__":
    sys.exit(main())
