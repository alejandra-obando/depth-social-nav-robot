"""Export the bag clock and selected measurements in acquisition order; keep MCAP intact."""
import argparse
import csv
import json
from pathlib import Path

from rosbags.highlevel import AnyReader

TOPICS = {"/cmd_vel", "/cmd_vel_safe", "/cmd_vel_dry", "/odometry/filtered",
          "/social_nav/state", "/social_nav/enable", "/social_nav/decision",
          "/social_nav/tracking", "/freno_obstaculo", "/parada", "/social_nav/event"}


def timeline(bag, output):
    counts = {}
    with AnyReader([bag]) as reader, output.open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(("bag_ns", "topic", "v_m_s", "w_rad_s", "x_m", "y_m", "detail"))
        conns = [c for c in reader.connections if c.topic in TOPICS]
        for conn, ns, data in reader.messages(connections=conns):
            m = reader.deserialize(data, conn.msgtype)
            topic = conn.topic
            x = y = v = w = detail = ""
            if topic == "/odometry/filtered":
                pos = m.pose.pose.position
                x, y = pos.x, pos.y
                v, w = m.twist.twist.linear.x, m.twist.twist.angular.z
            elif topic.startswith("/cmd_vel") or topic == "/social_nav/enable":
                tw = m.twist if topic == "/social_nav/enable" else m
                v, w = tw.linear.x, tw.angular.z
            else:
                detail = m.data
            writer.writerow((ns, topic, v, w, x, y, detail))
            counts[topic] = counts.get(topic, 0) + 1
    return counts


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("bag", type=Path)
    args = parser.parse_args()
    output = args.bag.parent / (args.bag.name + "_cronologia.csv")
    print(output, json.dumps(timeline(args.bag, output), indent=2))
