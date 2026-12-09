"""Read geographic mission waypoints and project them into local WGS84 ENU."""

import math
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
import yaml


def waypoint_config(world):
    share = Path(get_package_share_directory('vessel_system'))
    return str(share / 'config' / 'waypoints' / f'{world}.yaml')


def local_scales(latitude):
    phi = math.radians(latitude)
    eccentricity_squared = 6.69437999014e-3
    denominator = math.sqrt(1 - eccentricity_squared * math.sin(phi)**2)
    east = 6378137.0 * math.cos(phi) / denominator
    north = 6378137.0 * (1 - eccentricity_squared) / denominator**3
    return math.radians(east), math.radians(north)


def gps_to_enu(latitude, longitude, origin):
    east, north = local_scales(origin[0])
    delta_longitude = (longitude - origin[1] + 180.0) % 360.0 - 180.0
    return delta_longitude * east, (latitude - origin[0]) * north


def _coordinate(value, name):
    if (isinstance(value, bool) or not isinstance(value, (int, float))
            or not math.isfinite(value)):
        raise ValueError(f'{name} must be a finite number')
    return float(value)


def _position(mapping):
    latitude = _coordinate(mapping['latitude'], 'latitude')
    longitude = _coordinate(mapping['longitude'], 'longitude')
    if not -90.0 < latitude < 90.0 or not -180.0 <= longitude <= 180.0:
        raise ValueError('latitude or longitude is out of range for local ENU')
    return latitude, longitude


def load_waypoints(path, namespace, *, with_depth=False, with_altitude=False):
    """Return the common world origin and the selected route in local metres."""
    if with_depth and with_altitude:
        raise ValueError('depth and altitude cannot be requested together')
    try:
        with open(path, encoding='utf-8') as stream:
            mission = yaml.safe_load(stream)
        origin = _position(mission['origin'])
        route = mission['routes'][namespace]
        if not isinstance(route, list) or not route:
            raise ValueError('route must contain at least one waypoint')
        points = []
        for waypoint in route:
            xy = gps_to_enu(*_position(waypoint), origin)
            if with_depth:
                depth = _coordinate(waypoint['depth'], 'depth')
                if depth < 0:
                    raise ValueError('depth is positive down and must be nonnegative')
                xy = (*xy, depth)
            elif with_altitude:
                xy = (*xy, _coordinate(waypoint['altitude'], 'altitude'))
            points.append(xy)
        return origin, points
    except (OSError, KeyError, TypeError, ValueError, yaml.YAMLError) as exc:
        raise ValueError(f'Cannot load route {namespace!r} from {path}: {exc}') from exc
