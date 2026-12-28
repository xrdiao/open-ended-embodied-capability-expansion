"""Private simulation of the Go2 onboard-state interface, profile go2_onboard_state_v2."""
from dataclasses import dataclass

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation


PROFILE = "go2_onboard_state_v2"
POSITION_STD = np.array([.003, .003, .002])
LINEAR_STD = np.array([.020, .020, .012])
ANGULAR_STD = np.full(3, .015)
GYRO_BIAS_STD = np.full(3, .006)
ACCEL_STD = np.full(3, .08)
ACCEL_BIAS_STD = np.full(3, .035)
ATTITUDE_STD = np.deg2rad([.25, .25, .40])
ATTITUDE_BIAS_STD = np.deg2rad([.30, .30, .35])
XY_DRIFT_PER_M = .018
Z_DRIFT_PER_M = .006
YAW_DRIFT_PER_M = np.deg2rad(.15)


@dataclass(frozen=True)
class Sample:
    position: np.ndarray
    base_quaternion: np.ndarray
    imu_quaternion: np.ndarray
    linear: np.ndarray
    angular: np.ndarray
    gyro: np.ndarray
    acceleration: np.ndarray
    distance: float


class OnboardStateModel:
    """A sensor error model at the simulation boundary. No scene or target input."""

    def __init__(self, model, seed):
        self.model = model
        self.base_id = model.body("base").id
        self.imu_to_base = Rotation.from_quat(np.roll(model.site("imu").quat, -1))
        self.rng = np.random.default_rng(seed)
        self.attitude_bias = self.rng.normal(scale=ATTITUDE_BIAS_STD)
        self.gyro_bias = self.rng.normal(scale=GYRO_BIAS_STD)
        self.accel_bias = self.rng.normal(scale=ACCEL_BIAS_STD)
        drift_heading = self.rng.uniform(-np.pi, np.pi)
        self.bias_per_meter = np.array([XY_DRIFT_PER_M * np.cos(drift_heading),
                                        XY_DRIFT_PER_M * np.sin(drift_heading),
                                        self.rng.choice([-1, 1]) * Z_DRIFT_PER_M])
        self.yaw_sign = self.rng.choice([-1, 1])
        self.origin = None
        self.last_point = None
        self.distance = 0.
        self.estimated_distance = 0.
        self.previous_stamp = None
        self.velocity = np.empty(6)

    def sample(self, data):
        # Cached site/rigid-body sample at the same acquisition phase as the
        # bridge's clock and raw IMU. Never expose its absolute origin.
        base = data.body(self.base_id)
        body_rotation = Rotation.from_quat(np.roll(base.xquat, -1))
        if self.origin is None:
            self.origin = base.xpos.copy()
            matrix = body_rotation.as_matrix()
            self.local_yaw = Rotation.from_euler("z", -np.arctan2(matrix[1, 0], matrix[0, 0]))
            self.last_point = base.xpos[:2].copy()
        self.distance += np.linalg.norm(base.xpos[:2] - self.last_point)
        self.last_point[:] = base.xpos[:2]
        local_position = self.local_yaw.apply(base.xpos - self.origin)
        position = local_position + self.distance * self.bias_per_meter + self.rng.normal(scale=POSITION_STD)
        error = self.attitude_bias + self.rng.normal(scale=ATTITUDE_STD)
        yaw_drift = Rotation.from_euler("z", self.yaw_sign * self.distance * YAW_DRIFT_PER_M)
        estimate = yaw_drift * self.local_yaw * body_rotation * Rotation.from_rotvec(error)
        mujoco.mj_objectVelocity(self.model, data, mujoco.mjtObj.mjOBJ_XBODY,
                                self.base_id, self.velocity, 1)
        gyro = data.sensor("imu_gyro").data + self.gyro_bias + self.rng.normal(scale=ANGULAR_STD)
        accel = data.sensor("imu_accel").data + self.accel_bias + self.rng.normal(scale=ACCEL_STD)
        linear = self.velocity[3:] + self.rng.normal(scale=LINEAR_STD)
        if self.previous_stamp is not None:
            horizontal_speed = np.linalg.norm(estimate.apply(linear)[:2])
            self.estimated_distance += max(0., horizontal_speed - .04) * (data.time - self.previous_stamp)
        self.previous_stamp = data.time
        return Sample(position, estimate.as_quat(), (estimate * self.imu_to_base).as_quat(),
                      linear, self.imu_to_base.apply(gyro), gyro, accel, self.estimated_distance)


def covariance(sigma):
    return np.diag(np.square(sigma)).ravel().tolist()


def put_fields(message, fields, values):
    for field, value in zip(fields, values, strict=True):
        setattr(message, field, float(value))


def publish(stamp, sample, imu_publisher, odometry_publisher):
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Imu

    imu = Imu()
    imu.header.stamp, imu.header.frame_id = stamp, "imu_link"
    put_fields(imu.orientation, "xyzw", sample.imu_quaternion)
    put_fields(imu.angular_velocity, "xyz", sample.gyro)
    put_fields(imu.linear_acceleration, "xyz", sample.acceleration)
    orientation_uncertainty = np.hypot(ATTITUDE_STD, ATTITUDE_BIAS_STD)
    orientation_uncertainty[2] = np.hypot(orientation_uncertainty[2], sample.distance * YAW_DRIFT_PER_M)
    angular_uncertainty = np.hypot(ANGULAR_STD, GYRO_BIAS_STD)
    imu.orientation_covariance = covariance(orientation_uncertainty)
    imu.angular_velocity_covariance = covariance(angular_uncertainty)
    imu.linear_acceleration_covariance = covariance(np.hypot(ACCEL_STD, ACCEL_BIAS_STD))
    imu_publisher.publish(imu)

    odom = Odometry()
    odom.header.stamp, odom.header.frame_id = stamp, "odom_estimate"
    odom.child_frame_id = "base_link"
    put_fields(odom.pose.pose.position, "xyz", sample.position)
    put_fields(odom.pose.pose.orientation, "xyzw", sample.base_quaternion)
    put_fields(odom.twist.twist.linear, "xyz", sample.linear)
    put_fields(odom.twist.twist.angular, "xyz", sample.angular)
    drift_envelope = sample.distance * np.array([XY_DRIFT_PER_M, XY_DRIFT_PER_M, Z_DRIFT_PER_M])
    odom.pose.covariance = covariance(np.r_[np.hypot(POSITION_STD, drift_envelope), orientation_uncertainty])
    odom.twist.covariance = covariance(np.r_[LINEAR_STD, angular_uncertainty])
    odometry_publisher.publish(odom)
