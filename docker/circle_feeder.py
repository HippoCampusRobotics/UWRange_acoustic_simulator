#!/usr/bin/env python3
"""Stand-in for the Gazebo BlueROV in the UWRange ROS demo.

Publishes the ground truth of a vehicle moving on a horizontal circle (radius 2 m, centre (0, 0),
z = -0.3 m, 0.25 m/s; the same circle as circle_radius2.yaml) as nav_msgs/Odometry on
ground_truth/state and its depth (z) as std_msgs/Float32 on depth, both at 100 Hz, which is what
nodes/simulation_class.py subscribes to with "SimulationPath": false. Records the simulator's
ModemOut0..3, AcouERR0..3 and predict_state topics and writes a JSON summary.

Like Gazebo, the feeder also publishes /clock starting at 0 s (use_sim_time is set by run_demo.py):
the UKF in the simulation node starts its clock at t = 0, so wall-clock ROS time (about 1.7e9 s)
would give a first prediction step of decades and the filter would diverge. The feeder paces
itself with the wall clock (time.monotonic) because it is the one driving /clock.
"""

import argparse
import json
import math
import time

import numpy as np
import rospy
from acoustic_sim.msg import ModemOut
from geometry_msgs.msg import PointStamped
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from std_msgs.msg import Float32

RADIUS = 2.0
SPEED = 0.25
DEPTH = -0.3


def truth(t):
    w = SPEED / RADIUS
    a = w * t
    pos = (RADIUS * math.sin(a), RADIUS * math.cos(a), DEPTH)
    vel = (SPEED * math.cos(a), -SPEED * math.sin(a), 0.0)
    return pos, vel


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seconds", type=float, default=40.0)
    ap.add_argument("--out", required=True)
    args = ap.parse_args()

    rospy.init_node("circle_feeder")
    odom_pub = rospy.Publisher("ground_truth/state", Odometry, queue_size=1)
    depth_pub = rospy.Publisher("depth", Float32, queue_size=1)

    modem_counts = {}
    range_errors = []
    predicts = []

    def on_modem(msg):
        key = str(int(msg.id))
        modem_counts[key] = modem_counts.get(key, 0) + 1

    def on_err(msg):
        range_errors.append(float(msg.dist))

    def on_predict(msg):
        predicts.append((msg.header.stamp.to_sec(), msg.point.x, msg.point.y))

    for i in range(4):
        rospy.Subscriber("ModemOut%d" % i, ModemOut, on_modem)
        rospy.Subscriber("AcouERR%d" % i, ModemOut, on_err)
    rospy.Subscriber("predict_state", PointStamped, on_predict)

    clock_pub = rospy.Publisher("/clock", Clock, queue_size=1)

    # wait for the simulation node to subscribe (wall clock: /clock is not running yet)
    deadline = time.monotonic() + 30.0
    while odom_pub.get_num_connections() == 0 and time.monotonic() < deadline and not rospy.is_shutdown():
        clock_pub.publish(Clock(clock=rospy.Time.from_sec(0.0)))
        time.sleep(0.1)
    if odom_pub.get_num_connections() == 0:
        rospy.logerr("simulation node did not subscribe to ground_truth/state")
        raise SystemExit(2)
    time.sleep(1.0)

    t_start = 0.0
    wall0 = time.monotonic()
    step = 0
    while not rospy.is_shutdown():
        t = step * 0.01
        if t > args.seconds:
            break
        stamp = rospy.Time.from_sec(t)
        clock_pub.publish(Clock(clock=stamp))
        pos, vel = truth(t)
        msg = Odometry()
        msg.header.stamp = stamp
        msg.header.frame_id = "map"
        msg.pose.pose.position.x, msg.pose.pose.position.y, msg.pose.pose.position.z = pos
        msg.pose.pose.orientation.w = 1.0
        msg.twist.twist.linear.x, msg.twist.twist.linear.y, msg.twist.twist.linear.z = vel
        odom_pub.publish(msg)
        depth_pub.publish(Float32(data=pos[2]))
        step += 1
        delay = wall0 + step * 0.01 - time.monotonic()
        if delay > 0:
            time.sleep(delay)

    errs = []
    for stamp, x, y in predicts:
        t = stamp - t_start
        if t < args.seconds / 2.0 or t > args.seconds:
            continue
        pos, _ = truth(t)
        errs.append(math.hypot(x - pos[0], y - pos[1]))
    re = np.array(range_errors) if range_errors else np.zeros(1)
    result = {
        "modem_counts": modem_counts,
        "n_predict": len(predicts),
        "n_range_err": len(range_errors),
        "range_err_mean": float(re.mean()),
        "range_err_absmax": float(np.abs(re).max()),
        "samples": [[round(stamp - t_start, 2), round(x, 3), round(y, 3)] + [round(v, 3) for v in truth(stamp - t_start)[0][:2]]
                    for stamp, x, y in predicts[::max(1, len(predicts) // 10)]],
        "rmse_last_half": float(math.sqrt(sum(e * e for e in errs) / len(errs))) if errs else float("inf"),
    }
    with open(args.out, "w") as f:
        json.dump(result, f, indent=2)


if __name__ == "__main__":
    main()
