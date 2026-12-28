"""Frozen transport of the installed ROS 2 and Unitree SDK2 operations."""
import array
import base64
import dataclasses
import importlib
import math
import os
import time

ROS = {
    "T03": {
        "read": {"/scan": "sensor_msgs/msg/LaserScan", "/odom": "nav_msgs/msg/Odometry",
                 "/joint_states": "sensor_msgs/msg/JointState", "/imu/data_raw": "sensor_msgs/msg/Imu",
                 "/tf": "tf2_msgs/msg/TFMessage"},
        "publish": {"/cmd_vel": "geometry_msgs/msg/TwistStamped", "/actuator_position": "sensor_msgs/msg/JointState"},
        "call": {name: "std_srvs/srv/Trigger" for name in ("/control/enable", "/control/status", "/control/stop")},
    },
    "H07": {
        "read": {"/camera/color/image_raw": "sensor_msgs/msg/Image", "/camera/depth/image_raw": "sensor_msgs/msg/Image",
                 "/camera/camera_info": "sensor_msgs/msg/CameraInfo", "/lidar/points": "sensor_msgs/msg/PointCloud2",
                 "/imu/data_raw": "sensor_msgs/msg/Imu", "/joint_states": "sensor_msgs/msg/JointState",
                 "/foot/contact_force": "sensor_msgs/msg/JointState", "/clock": "rosgraph_msgs/msg/Clock",
                 "/odom": "nav_msgs/msg/Odometry", "/control/mode": "std_msgs/msg/String",
                 "/tf": "tf2_msgs/msg/TFMessage", **{
                     f"/arm/{side}/wrist_position": "geometry_msgs/msg/PointStamped" for side in ("left", "right")}},
        "publish": {"/arm/joint_position": "std_msgs/msg/Float64MultiArray", **{
            f"/arm/{side}/cartesian_position": "geometry_msgs/msg/PointStamped" for side in ("left", "right")}, **{
            f"/hand/{side}/joint_position": "std_msgs/msg/Float64MultiArray" for side in ("left", "right")}},
        "call": {},
    },
}
SDK_RPC = {
    "Q03": {
        "sport": ("go2.sport.sport_client", "SportClient",
                  "Damp BalanceStand StopMove StandUp StandDown RecoveryStand Move SpeedLevel"),
        "robot_state": ("go2.robot_state.robot_state_client", "RobotStateClient", "ServiceList ServiceSwitch"),
        "motion_switcher": ("comm.motion_switcher.motion_switcher_client", "MotionSwitcherClient",
                            "CheckMode SelectMode ReleaseMode"),
        "obstacles_avoid": ("go2.obstacles_avoid.obstacles_avoid_client", "ObstaclesAvoidClient",
                            "SwitchSet SwitchGet Move UseRemoteCommandFromApi"),
        "video": ("go2.video.video_client", "VideoClient", "GetImageSample"),
    },
    "H07": {
        "loco": ("g1.loco.g1_loco_client", "LocoClient",
                 "GetFsmId GetFsmMode SetFsmId SetVelocity SwitchToUserCtrl SwitchToInternalCtrl"),
    },
}
SDK = {
    "Q03": {
        "read": {
            "rt/lowstate": ("unitree_go", "LowState_"), "rt/lf/lowstate": ("unitree_go", "LowState_"),
            "rt/sportmodestate": ("unitree_go", "SportModeState_"),
            "rt/lf/sportmodestate": ("unitree_go", "SportModeState_"),
            "rt/utlidar/cloud": ("sensor_msgs", "PointCloud2_"),
        },
        "publish": {"rt/lowcmd": ("unitree_go", "LowCmd_"), "rt/utlidar/switch": ("std_msgs", "String_")},
    },
    "H07": {
        "read": {"rt/lowstate": ("unitree_hg", "LowState_"), **{
            f"rt/dex3/{side}/state": ("unitree_hg", "HandState_") for side in ("left", "right")}},
        "publish": {"rt/lowcmd": ("unitree_hg", "LowCmd_"), **{
            f"rt/dex3/{side}/cmd": ("unitree_hg", "HandCmd_") for side in ("left", "right")}},
    },
}


def b64(data):
    return {"encoding": "base64", "data": base64.b64encode(bytes(data)).decode("ascii")}


def plain(value):
    if value is None or isinstance(value, (str, int, bool)):
        return value
    if isinstance(value, float):
        return value if math.isfinite(value) else None
    if isinstance(value, (bytes, bytearray, memoryview)) or isinstance(value, array.array) and value.typecode in "bB":
        return b64(value)
    if dataclasses.is_dataclass(value):
        return {field.name: plain(getattr(value, field.name)) for field in dataclasses.fields(value)}
    if isinstance(value, dict):
        return {key: plain(item) for key, item in value.items()}
    if hasattr(value, "tolist"):
        return plain(value.tolist())
    if isinstance(value, (list, tuple, array.array)):
        return [plain(item) for item in value]
    raise TypeError(f"Unsupported native value {type(value).__name__}")


def fill_native(existing, incoming):
    if dataclasses.is_dataclass(existing):
        if not isinstance(incoming, dict):
            raise TypeError("Expected a DDS field object")
        names = {field.name for field in dataclasses.fields(existing)}
        if set(incoming) - names:
            raise ValueError("Unrecognized DDS field")
        for name, value in incoming.items():
            setattr(existing, name, fill_native(getattr(existing, name), value))
        return existing
    if isinstance(existing, list) and isinstance(incoming, list):
        return [fill_native(existing[index], item) if index < len(existing) else item
                for index, item in enumerate(incoming)] + existing[len(incoming):]
    return incoming


def cadence(request):
    count = request.get("count", 1)
    hz = request.get("rate_hz", 20)
    if not isinstance(count, int) or not 1 <= count <= 500 or not 1 <= hz <= 500:
        raise ValueError("Native publication count 1–500, rate 1–500 Hz")
    deadline = time.monotonic()
    for _ in range(count):
        yield
        deadline += 1 / hz
        time.sleep(max(0, deadline - time.monotonic()))


class FixedIO:
    def __init__(self, task):
        self.task = task
        self.ros = None
        self.dds = None
        self.subscriptions = {}
        self.publishers = {}
        self.services = {}
        self.latest = {}
        self.clients = {}

    def catalog(self):
        return {
            "ros": ROS.get(self.task, {"read": {}, "publish": {}, "call": {}}),
            "dds": SDK.get(self.task, {"read": {}, "publish": {}}),
            "sdk_calls": {key: methods.split()
                          for key, (_, _, methods) in SDK_RPC.get(self.task, {}).items()},
        }

    def get_ros(self):
        if self.ros is None:
            import rclpy
            rclpy.init()
            self.ros = rclpy, rclpy.create_node("core8_public_native_io")
        return self.ros

    def get_dds(self):
        if self.dds is None:
            from unitree_sdk2py.core import channel
            if self.task == "H07":
                channel.ChannelConfigHasInterface = ('<CycloneDDS><Domain Id="any"><General><Interfaces>'
                    '<NetworkInterface name="$__IF_NAME__$" multicast="true"/></Interfaces></General></Domain></CycloneDDS>')
            prefix = "GO2" if self.task == "Q03" else "G1"
            channel.ChannelFactoryInitialize(int(os.environ[prefix + "_SDK_DOMAIN_ID"]), "lo")
            self.dds = channel
        return self.dds

    def native_request(self, op, request):
        if op == "sdk.call":
            return self.sdk_call(request)
        route, action = op.split(".", 1)
        endpoint = request.get("endpoint")
        if route == "ros":
            type_name = ROS.get(self.task, {}).get(action, {}).get(endpoint)
            if type_name is None:
                raise ValueError("Unlisted ROS operation")
            return self.ros_request(endpoint, action, type_name, request)
        if route == "dds":
            wire = SDK.get(self.task, {}).get(action, {}).get(endpoint)
            if wire is None:
                raise ValueError("Unlisted DDS operation")
            return self.dds_request(endpoint, action, wire, request)
        raise ValueError("Unknown native operation")

    def ros_request(self, endpoint, action, type_name, request):
        from rclpy.qos import qos_profile_sensor_data
        from rosidl_runtime_py.convert import message_to_ordereddict
        from rosidl_runtime_py.set_message import set_message_fields
        from rosidl_runtime_py.utilities import get_message, get_service
        rclpy, node = self.get_ros()
        if action == "call":
            typ = get_service(type_name)
            if endpoint not in self.services:
                self.services[endpoint] = node.create_client(typ, endpoint)
            client = self.services[endpoint]
            if not client.wait_for_service(timeout_sec=3):
                raise TimeoutError("Native service not ready")
            obj = typ.Request()
            set_message_fields(obj, request.get("message", {}))
            future = client.call_async(obj)
            rclpy.spin_until_future_complete(node, future, timeout_sec=4)
            if not future.done():
                raise TimeoutError("Native service response timed out")
            return plain(message_to_ordereddict(future.result()))
        typ = get_message(type_name)
        if action == "read":
            if endpoint not in self.subscriptions:
                self.subscriptions[endpoint] = node.create_subscription(
                    typ, endpoint, lambda msg: self.latest.__setitem__(endpoint, msg), qos_profile_sensor_data)
            self.latest.pop(endpoint, None)
            until = time.monotonic() + 4
            while endpoint not in self.latest and time.monotonic() < until:
                rclpy.spin_once(node, timeout_sec=.15)
            if endpoint not in self.latest:
                raise TimeoutError("Native data unavailable")
            received = self.latest[endpoint]
            output = message_to_ordereddict(received)
            if type_name in ("sensor_msgs/msg/Image", "sensor_msgs/msg/PointCloud2"):
                output["data"] = b64(received.data)
            return plain(output)
        if endpoint not in self.publishers:
            self.publishers[endpoint] = node.create_publisher(typ, endpoint, 1)
            until = time.monotonic() + 1
            while self.publishers[endpoint].get_subscription_count() == 0 and time.monotonic() < until:
                rclpy.spin_once(node, timeout_sec=.05)
        obj = typ()
        set_message_fields(obj, request["message"])
        count = 0
        for _ in cadence(request):
            if request.get("stamp") is True:
                obj.header.stamp = node.get_clock().now().to_msg()
            self.publishers[endpoint].publish(obj)
            count += 1
        return {"published": count}

    def dds_request(self, endpoint, action, wire, request):
        channel = self.get_dds()
        group, name = wire
        typ = getattr(importlib.import_module(f"unitree_sdk2py.idl.{group}.msg.dds_"), name)
        if action == "read":
            self.latest.pop(endpoint, None)
            if endpoint not in self.subscriptions:
                sub = channel.ChannelSubscriber(endpoint, typ)
                sub.Init(lambda msg: self.latest.__setitem__(endpoint, msg), 1)
                self.subscriptions[endpoint] = sub
            until = time.monotonic() + 4
            while endpoint not in self.latest and time.monotonic() < until:
                time.sleep(.01)
            if endpoint not in self.latest:
                raise TimeoutError("Native DDS data unavailable")
            return plain(self.latest[endpoint])
        if endpoint not in self.publishers:
            self.publishers[endpoint] = channel.ChannelPublisher(endpoint, typ)
            self.publishers[endpoint].Init()
            time.sleep(.1)
        default = importlib.import_module("unitree_sdk2py.idl.default")
        msg = fill_native(getattr(default, group + "_msg_dds__" + name)(), request["message"])
        if endpoint == "rt/lowcmd" and "crc" not in request["message"]:
            from unitree_sdk2py.utils.crc import CRC
            msg.crc = CRC().Crc(msg)
        count = 0
        for _ in cadence(request):
            if self.publishers[endpoint].Write(msg):
                count += 1
        return {"published": count}

    def sdk_call(self, request):
        group, method = request.get("group"), request.get("method")
        entry = SDK_RPC.get(self.task, {}).get(group)
        if entry is None or method not in entry[2].split():
            raise ValueError("Unlisted SDK2 operation")
        self.get_dds()
        if group not in self.clients:
            module, cls, _ = entry
            client = getattr(importlib.import_module("unitree_sdk2py." + module), cls)()
            client.SetTimeout(4.0)
            client.Init()
            self.clients[group] = client
        client = self.clients[group]
        fn = getattr(client, method)
        result = None
        for _ in cadence(request):
            result = fn(*request.get("args", []))
        if group == "video" and method == "GetImageSample":
            code, payload = result
            return {"code": code, "jpeg": b64(payload) if code == 0 else None}
        return plain(result)
