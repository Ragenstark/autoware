"""Generate one navigation instruction per odometry message from the Campus Ost bag."""

import argparse
from bisect import bisect_right
import csv
from pathlib import Path
import sys

from autoware_planning_msgs.msg import LaneletRoute
import lanelet2
from nav_msgs.msg import Odometry
import numpy as np
from rclpy.serialization import deserialize_message
import rosbag2_py
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "third_party/alpamayo-autoware/src/alpamayo_ros"))
from alpamayo_ros.nav_text import DRIVABLE_SUBTYPES

ROUTE = "/planning/mission_planning/route"
ODOMETRY = "/localization/kinematic_state"


def load_map(path):
    # The upstream loader uses MGRS. Campus Ost uses a local Cartesian origin.
    config = yaml.safe_load(path.with_name("map_projector_info.yaml").read_text())
    if config["projector_type"] != "LocalCartesian":
        raise ValueError(f"Unsupported map projection: {config['projector_type']}")
    origin = config["map_origin"]
    projector = lanelet2.projection.LocalCartesianProjector(
        lanelet2.io.Origin(origin["latitude"], origin["longitude"], origin["altitude"])
    )
    lanelets = lanelet2.io.load(str(path), projector)
    result = {}
    for lane in lanelets.laneletLayer:
        attrs = lane.attributes
        if "subtype" in attrs and attrs["subtype"] in DRIVABLE_SUBTYPES:
            result[lane.id] = {
                "centerline": np.array([(p.x, p.y) for p in lane.centerline]),
                "turn_direction": attrs["turn_direction"] if "turn_direction" in attrs else "",
            }
    return result


class RouteNavigation:
    """Locate odometry along the route polyline and announce tagged turn intervals."""

    def __init__(self, lanes, route_ids):
        starts, vectors, lengths = [], [], []
        self.turn_ends = []
        self.turns = []
        offset = 0.0
        for lane_id in route_ids:
            lane = lanes[lane_id]
            points = lane["centerline"]
            delta = np.diff(points, axis=0)
            length = np.linalg.norm(delta, axis=1)
            valid = length > 0
            if not np.any(valid):
                raise ValueError(f"Lanelet {lane_id} has no usable centerline segments")
            starts.extend(points[:-1][valid])
            vectors.extend(delta[valid])
            lengths.extend(length[valid])
            start = offset
            offset += length.sum()
            if lane["turn_direction"] in ("left", "right"):
                self.turns.append((start, lane["turn_direction"]))
                self.turn_ends.append(offset)

        self.starts = np.array(starts)
        self.lengths = np.array(lengths)
        self.tangents = np.array(vectors) / self.lengths[:, None]
        self.offsets = np.r_[0.0, np.cumsum(self.lengths)[:-1]]
        self.last_xy = None
        self.last_s = None

    def instruction(self, xy):
        delta = xy - self.starts
        along = np.clip(np.sum(delta * self.tangents, axis=1), 0, self.lengths)
        residual = delta - along[:, None] * self.tangents
        errors = np.linalg.norm(residual, axis=1)
        positions = self.offsets + along
        if self.last_xy is not None:
            # At crossings prefer the local route branch if it fits the fix equally well.
            travel = np.linalg.norm(xy - self.last_xy)
            local = np.abs(positions - self.last_s) <= 2 * travel + 2.0
            if np.any(local) and errors[local].min() <= errors.min() + 0.5:
                errors[~local] = np.inf
        s = positions[np.argmin(errors)]
        self.last_xy, self.last_s = xy, s
        index = bisect_right(self.turn_ends, s)
        if index == len(self.turns):
            return "Continue straight"
        start, direction = self.turns[index]
        if s >= start:
            return f"Turn {direction}"
        return f"Turn {direction} in {round(start - s)}m"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bag", type=Path, default=ROOT / "data/bags")
    parser.add_argument("--map", type=Path, default=ROOT / "data/campus_ost/lanelet2_map.osm")
    args = parser.parse_args()
    lanes = load_map(args.map)
    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=str(args.bag), storage_id="mcap"),
        rosbag2_py.ConverterOptions("", ""),
    )
    reader.set_filter(rosbag2_py.StorageFilter(topics=[ROUTE, ODOMETRY]))

    writer = csv.writer(sys.stdout)
    writer.writerow(["bag_time_ns", "odom_stamp_ns", "navigation_text"])
    navigation = None
    count = 0
    while reader.has_next():
        topic, data, bag_time = reader.read_next()
        msg = deserialize_message(data, LaneletRoute if topic == ROUTE else Odometry)
        if msg.header.frame_id != "map":
            raise ValueError(f"{topic}: expected map frame, got {msg.header.frame_id!r}")
        if topic == ROUTE:
            route_ids = [s.preferred_primitive.id for s in msg.segments]
            missing = set(route_ids).difference(lanes)
            if missing:
                raise ValueError(f"Route lanelets missing from drivable map: {sorted(missing)}")
            navigation = RouteNavigation(lanes, route_ids) if route_ids else None
            continue
        if navigation is not None:
            pos = msg.pose.pose.position
            text = navigation.instruction(np.array([pos.x, pos.y]))
            stamp = msg.header.stamp
            writer.writerow([bag_time, stamp.sec * 10**9 + stamp.nanosec, text])
            count += 1
    if not count:
        raise SystemExit("No odometry messages with an active route.")


if __name__ == "__main__":
    main()
