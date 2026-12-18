from dataclasses import dataclass
from typing import Callable, Optional

from mavros_msgs.msg import HomePosition
from rclpy.callback_groups import CallbackGroup
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import NavSatFix
from std_msgs.msg import Float64

from .coordinate_transformer import GlobalPoint


@dataclass
class GPSState:
    """Latest normalized GPS and home position telemetry from MAVROS."""

    has_fix: bool = False
    latitude: float = 0.0
    longitude: float = 0.0
    altitude_amsl: float = 0.0
    relative_altitude: float = 0.0
    compass_heading: float = 0.0

    has_home: bool = False
    home_latitude: float = 0.0
    home_longitude: float = 0.0
    home_altitude: float = 0.0


class GPSAdapter:
    """
    Subscribes to MAVROS global position and home topics within the UAV namespace.

    Provides normalized GPS state for telemetry verification and future global
    waypoint navigation without requiring a separate ROS process.
    """

    def __init__(
        self,
        node: Node,
        callback_group: Optional[CallbackGroup] = None,
        on_home_updated: Optional[Callable[[GlobalPoint], None]] = None,
    ) -> None:
        self.node = node
        self.state = GPSState()
        self._on_home_updated = on_home_updated

        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            depth=10,
        )

        self._global_sub = node.create_subscription(
            NavSatFix,
            'global_position/global',
            self._global_callback,
            sensor_qos,
            callback_group=callback_group,
        )

        self._rel_alt_sub = node.create_subscription(
            Float64,
            'global_position/rel_alt',
            self._rel_alt_callback,
            sensor_qos,
            callback_group=callback_group,
        )

        self._compass_sub = node.create_subscription(
            Float64,
            'global_position/compass_hdg',
            self._compass_callback,
            sensor_qos,
            callback_group=callback_group,
        )

        self._home_sub = node.create_subscription(
            HomePosition,
            'home_position/home',
            self._home_callback,
            sensor_qos,
            callback_group=callback_group,
        )

    def _global_callback(self, msg: NavSatFix) -> None:
        self.state.has_fix = msg.status.status >= 0
        self.state.latitude = float(msg.latitude)
        self.state.longitude = float(msg.longitude)
        self.state.altitude_amsl = float(msg.altitude)

    def _rel_alt_callback(self, msg: Float64) -> None:
        self.state.relative_altitude = float(msg.data)

    def _compass_callback(self, msg: Float64) -> None:
        self.state.compass_heading = float(msg.data)

    def _home_callback(self, msg: HomePosition) -> None:
        self.state.has_home = True
        self.state.home_latitude = float(msg.geo.latitude)
        self.state.home_longitude = float(msg.geo.longitude)
        self.state.home_altitude = float(msg.geo.altitude)

        if self._on_home_updated is not None:
            self._on_home_updated(
                GlobalPoint(
                    latitude=self.state.home_latitude,
                    longitude=self.state.home_longitude,
                    relative_altitude=0.0,
                )
            )
