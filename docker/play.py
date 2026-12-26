#!/usr/bin/env python3
"""Give a complete UTBM bag to the node without losing messages (ROS Noetic).

usage: play.py <bag> <report file> [highest speed, times real time]

`rosbag play` keeps its rate also when the node is late, and the node then drops scans (its queue
holds 20). This player sends the same messages in the same order, but waits while it is more than
MAX_AHEAD seconds of data in front of the last odometry of the node.
"""
import sys
import time

import rosbag
import rospy
from nav_msgs.msg import Odometry

LIDAR, IMU = "/hdl32e_left/velodyne_packets", "/imu/data"
MAX_AHEAD = 1.0      # seconds of data; the node itself needs 60 IMU messages and two scans
STALL = 120.0        # seconds without odometry before the player gives up


class Player:
    """Send messages and keep the time of the last odometry."""

    def __init__(self):
        self.odometry = None
        self.count = 0
        self.changed = time.time()
        self.publishers = {}
        rospy.Subscriber("/Odometry_after_opt", Odometry, self.on_odometry, queue_size=1000)

    def on_odometry(self, msg):
        """Store the end time of the last sweep that the node has finished."""
        self.odometry = msg.header.stamp.to_sec()
        self.count += 1
        self.changed = time.time()

    def connect(self, topic, kind):
        """Create a publisher and wait for the node."""
        pub = rospy.Publisher(topic, kind, queue_size=2000)  # more than MAX_AHEAD of messages
        while pub.get_num_connections() == 0 and not rospy.is_shutdown():
            time.sleep(0.05)
        self.publishers[topic] = pub

    def wait_for_node(self, stamp):
        """Return when the message at `stamp` is not too far in front of the node."""
        begin = time.time()
        # Without odometry the node is still in its static initialisation (3 s of IMU data).
        while self.odometry is not None and stamp - self.odometry > MAX_AHEAD:
            if rospy.is_shutdown():
                break
            if time.time() - max(self.changed, begin) > STALL:
                raise SystemExit(f"[play] no odometry for {STALL:.0f} s: the node hangs")
            time.sleep(0.002)


def main():
    """Play one sequence and write how many scans were sent."""
    path, report = sys.argv[1:3]
    speed = float(sys.argv[3]) if len(sys.argv) > 3 else 1.0
    rospy.init_node("player")
    player = Player()
    sent = {LIDAR: 0, IMU: 0}
    begin = time.time()
    first = stamp = None
    with rosbag.Bag(path) as bag:
        for topic in (LIDAR, IMU):
            for _, msg, _ in bag.read_messages([topic]):
                player.connect(topic, type(msg))
                break
        for topic, msg, _ in bag.read_messages([LIDAR, IMU]):
            if rospy.is_shutdown():
                raise SystemExit("[play] the node stopped")
            stamp = msg.header.stamp.to_sec()
            if first is None:
                first, begin, due = stamp, time.time(), time.time()
            if topic == LIDAR:
                # Real time until the first odometry, then up to the given speed.
                due += 0.1 / (speed if player.odometry else 1.0)
                time.sleep(max(0.0, due - time.time()))
                due = max(due, time.time() - 1.0)
            player.wait_for_node(stamp)
            player.publishers[topic].publish(msg)
            sent[topic] += 1
    while time.time() - player.changed < 10 and not rospy.is_shutdown():
        time.sleep(1)
    print(f"[play] {sent[LIDAR]} scans and {sent[IMU]} IMU messages sent, {player.count} sweeps processed; "
          f"{stamp - first:.0f} s of data in {player.changed - begin:.0f} s", flush=True)
    with open(report, "w", encoding="ascii") as out:
        out.write(f"{sent[LIDAR]}\n")


if __name__ == "__main__":
    main()
