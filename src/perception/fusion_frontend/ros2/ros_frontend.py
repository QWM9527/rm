import json
import sys
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data as qos
from message_filters import Subscriber, ApproximateTimeSynchronizer
from cv_bridge import CvBridge
from sensor_msgs.msg import PointCloud2, Image, PointField
from sensor_msgs_py import point_cloud2 as pc
from std_msgs.msg import Header
from core.fusion import fuse


def main():
    with open(sys.argv[1], encoding="utf-8-sig") as f:
        cfg = json.load(f)
    if cfg.get("demo", True):
        sys.exit("Demo calibration blocked. Supply measured config.")
    rclpy.init()
    node = rclpy.create_node("four_sensor_frontend")
    bridge = CvBridge()
    pubs = [node.create_publisher(Image, f"fusion/depth{i}", qos) for i in range(2)]
    out = node.create_publisher(PointCloud2, "fusion/points", qos)
    names = "x y z r0 g0 b0 r1 g1 b1".split()
    fields = [PointField(name=n, offset=i*4, datatype=PointField.FLOAT32, count=1)
              for i,n in enumerate(names)]

    def callback(*msgs):
        if [m.header.frame_id for m in msgs] != cfg["frames"]:
            node.get_logger().error("Unexpected input frames", throttle_duration_sec=3)
            return
        stamps = [m.header.stamp for m in msgs]
        times = [s.sec*10**9+s.nanosec for s in stamps]
        clouds = [pc.read_points_numpy(m, field_names=["x","y","z"]) for m in msgs[:2]]
        images = [bridge.imgmsg_to_cv2(m, "rgb8") for m in msgs[2:]]
        data, depths = fuse(cfg, times, clouds, images)
        header = Header(stamp=stamps[0], frame_id=cfg["base"])
        out.publish(pc.create_cloud(header, fields, data))
        for pub, depth, src in zip(pubs, depths, msgs[2:]):
            msg = bridge.cv2_to_imgmsg(depth, encoding="32FC1")
            msg.header = src.header
            pub.publish(msg)

    subs = [Subscriber(node, t, name, qos_profile=qos)
            for t,name in zip([PointCloud2,PointCloud2,Image,Image],cfg["topics"])]
    sync = ApproximateTimeSynchronizer(subs, 12, cfg["slop_ms"]/1000)
    sync.registerCallback(callback)
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
