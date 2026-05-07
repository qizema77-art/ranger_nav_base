#!/usr/bin/env python3
import rospy
from sensor_msgs.msg import PointCloud, PointCloud2, PointField
from std_msgs.msg import Header
import sensor_msgs.point_cloud2 as pc2


class PointCloudToPC2:
    def __init__(self):
        self.in_topic = rospy.get_param("~input", "/livox/lidar")
        self.out_topic = rospy.get_param("~output", "/livox/lidar_pc2")
        self.frame_override = rospy.get_param("~frame_id", "")

        self.pub = rospy.Publisher(self.out_topic, PointCloud2, queue_size=5)
        self.sub = rospy.Subscriber(self.in_topic, PointCloud, self.cb, queue_size=5)

    def cb(self, msg: PointCloud):
        # Try to preserve intensity from channels if available.
        intensity_map = None
        for ch in msg.channels:
            if ch.name == "intensity" and len(ch.values) == len(msg.points):
                intensity_map = ch.values
                break

        header = Header()
        header.stamp = msg.header.stamp
        header.frame_id = self.frame_override if self.frame_override else msg.header.frame_id

        fields = [
            PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
            PointField(name="intensity", offset=12, datatype=PointField.FLOAT32, count=1),
        ]

        if intensity_map is None:
            points = [(p.x, p.y, p.z, 0.0) for p in msg.points]
        else:
            points = [(p.x, p.y, p.z, float(i)) for p, i in zip(msg.points, intensity_map)]

        pc2_msg = pc2.create_cloud(header, fields, points)
        self.pub.publish(pc2_msg)


if __name__ == "__main__":
    rospy.init_node("pointcloud_to_pc2")
    PointCloudToPC2()
    rospy.spin()
