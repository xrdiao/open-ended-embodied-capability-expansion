"""Read-only adapter for the documented Go2 lidar_link PointCloud2 contract."""
import numpy as np
from sensor_msgs.msg import PointField
from sensor_msgs_py import point_cloud2


def decode_go2_lidar(message):
    if message.header.frame_id != "lidar_link":
        raise ValueError("Expected raw points in lidar_link")
    semantic = {field.name: field for field in message.fields}
    names = ("x", "y", "z")
    for name in names:
        field = semantic.get(name)
        if field is None or field.datatype != PointField.FLOAT32 or field.count != 1:
            raise ValueError("Expected scalar XYZ float32 fields")
    if message.row_step != message.width*message.point_step:
        raise ValueError("Expected packed ROS rows in the Go2 bridge")
    stamp = message.header.stamp
    ns = 1_000_000_000*stamp.sec+stamp.nanosec
    points = point_cloud2.read_points_numpy(message, field_names=list(names), skip_nans=False)
    return ns,np.asarray(points,dtype=np.float64).reshape(-1,3)
