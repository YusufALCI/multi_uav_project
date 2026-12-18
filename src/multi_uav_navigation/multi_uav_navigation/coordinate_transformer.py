from dataclasses import dataclass
import math
from typing import Optional

from .local_navigation import LocalPoint


EARTH_RADIUS_M = 6378137.0


@dataclass(frozen=True, slots=True)
class GlobalPoint:
    """
    Global WGS84 coordinate with explicit home-relative altitude.

    Keeping relative_altitude explicit avoids mixing WGS84 ellipsoidal height,
    AMSL altitude, and local home-relative Z altitude.
    """

    latitude: float
    longitude: float
    relative_altitude: float


class CoordinateTransformer:
    """
    Converts between global WGS84 coordinates and local ENU coordinates
    relative to a configured home origin.
    """

    def __init__(self, origin: Optional[GlobalPoint] = None) -> None:
        self._origin: Optional[GlobalPoint] = origin

    @property
    def origin(self) -> Optional[GlobalPoint]:
        return self._origin

    @property
    def has_origin(self) -> bool:
        return self._origin is not None

    def set_origin(self, origin: GlobalPoint) -> None:
        if not -90.0 <= origin.latitude <= 90.0:
            raise ValueError('Origin latitude must be between -90 and 90 degrees.')
        if not -180.0 <= origin.longitude <= 180.0:
            raise ValueError('Origin longitude must be between -180 and 180 degrees.')
        self._origin = origin

    def global_to_local(self, point: GlobalPoint) -> LocalPoint:
        """Convert WGS84 lat/lon + relative_altitude to local ENU (x=E, y=N, z=U)."""
        if self._origin is None:
            raise RuntimeError('CoordinateTransformer origin is not set.')

        lat0_rad = math.radians(self._origin.latitude)
        d_lat = math.radians(point.latitude - self._origin.latitude)
        d_lon = math.radians(point.longitude - self._origin.longitude)

        east_x = d_lon * math.cos(lat0_rad) * EARTH_RADIUS_M
        north_y = d_lat * EARTH_RADIUS_M
        up_z = point.relative_altitude - self._origin.relative_altitude

        return LocalPoint(x=east_x, y=north_y, z=up_z)

    def local_to_global(self, point: LocalPoint) -> GlobalPoint:
        """Convert local ENU (x=E, y=N, z=U) to WGS84 lat/lon + relative_altitude."""
        if self._origin is None:
            raise RuntimeError('CoordinateTransformer origin is not set.')

        lat0_rad = math.radians(self._origin.latitude)
        cos_lat0 = math.cos(lat0_rad)

        if abs(cos_lat0) < 1e-9:
            raise ValueError('Origin latitude too close to poles for tangent ENU projection.')

        d_lat_deg = math.degrees(point.y / EARTH_RADIUS_M)
        d_lon_deg = math.degrees(point.x / (EARTH_RADIUS_M * cos_lat0))

        return GlobalPoint(
            latitude=self._origin.latitude + d_lat_deg,
            longitude=self._origin.longitude + d_lon_deg,
            relative_altitude=self._origin.relative_altitude + point.z,
        )
