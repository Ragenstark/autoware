"""根据 MCAP 中的 LaneletRoute，为路线上的候选左转和右转添加 turn_direction。"""

import argparse
from pathlib import Path
from tempfile import NamedTemporaryFile
import xml.etree.ElementTree as ET

import numpy as np
from rclpy.serialization import deserialize_message
import rosbag2_py
from autoware_planning_msgs.msg import LaneletRoute

from annotate_map_turns import heading_change
from generate_nav_text import ROOT, ROUTE, load_map


def read_routes(bag):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id="mcap"),
                rosbag2_py.ConverterOptions("", ""))
    reader.set_filter(rosbag2_py.StorageFilter(topics=[ROUTE]))
    routes = []
    while reader.has_next():
        _, data, _ = reader.read_next()
        route = deserialize_message(data, LaneletRoute)
        if route.segments:
            routes.append(tuple(segment.preferred_primitive.id for segment in route.segments))
    if not routes:
        raise ValueError(f"{bag} 中没有包含车道段的 {ROUTE} 消息")
    return routes


def find_turn_candidates(lanes, routes, route_ids, tagged):
    centerlines = {lane_id: lane["centerline"] for lane_id, lane in lanes.items()}
    starts = np.array([points[0] for points in centerlines.values()])
    ends = np.array([points[-1] for points in centerlines.values()])
    junctions = set()
    shallow_bends = {}
    candidates = {}
    for lane_id in route_ids:
        points = centerlines[lane_id]
        shared_start = np.count_nonzero(np.linalg.norm(starts - points[0], axis=1) < 0.5) > 1
        shared_end = np.count_nonzero(np.linalg.norm(ends - points[-1], axis=1) < 0.5) > 1
        if shared_start or shared_end:
            junctions.add(lane_id)
        angle = heading_change(points)
        if angle is None or lane_id in tagged:
            continue
        if lane_id in junctions and 35 <= abs(angle) <= 135:
            candidates[lane_id] = angle
        elif 15 <= abs(angle) < 35:
            shallow_bends[lane_id] = angle

    # A junction can be split into two bends that are each below the turn threshold.
    for route in routes:
        for first, second in zip(route, route[1:]):
            if first == second or first not in shallow_bends or second not in shallow_bends:
                continue
            first_angle, second_angle = shallow_bends[first], shallow_bends[second]
            if first_angle * second_angle <= 0 or not ({first, second} & junctions):
                continue
            entry, exit_ = centerlines[first], centerlines[second]
            if np.linalg.norm(entry[-1] - exit_[0]) >= 0.5:
                continue
            angle = heading_change(np.concatenate((entry[:-1], exit_)))
            if angle is not None and 35 <= abs(angle) <= 135 and angle * first_angle > 0:
                candidates[first] = angle
                del shallow_bends[first], shallow_bends[second]

    return candidates


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bag", type=Path, default=ROOT / "data/bags")
    parser.add_argument("--map", type=Path, default=ROOT / "data/campus_ost/lanelet2_map.osm")
    parser.add_argument("--output", type=Path, help="默认写入输入地图旁的 *.route-candidates.osm")
    args = parser.parse_args()
    output = args.output or args.map.with_suffix(".route-candidates.osm")
    if output.resolve() == args.map.resolve():
        parser.error("输出文件必须与输入地图不同")

    lanes = load_map(args.map)
    routes = read_routes(args.bag)
    route_ids = list(dict.fromkeys(lane_id for route in routes for lane_id in route))
    missing = set(route_ids).difference(lanes)
    if missing:
        parser.error(f"地图中找不到路线车道 {sorted(missing)}")
    tree = ET.parse(args.map)
    relations = {int(r.get("id")): r for r in tree.findall("relation")}
    tagged = {lane_id for lane_id in route_ids if relations[lane_id].find("tag[@k='turn_direction']") is not None}
    candidates = find_turn_candidates(lanes, routes, route_ids, tagged)
    for lane_id in route_ids:
        if lane_id in candidates:
            angle = candidates[lane_id]
            direction = "left" if angle > 0 else "right"
            ET.SubElement(relations[lane_id], "tag", k="turn_direction", v=direction)
            print(f"{lane_id}: {direction} ({angle:+.1f}°)")
    ET.indent(tree, space="  ")
    with NamedTemporaryFile(dir=output.parent, delete=False) as tmp:
        temp_path = Path(tmp.name)
    try:
        tree.write(temp_path, encoding="utf-8", xml_declaration=True)
        temp_path.replace(output)
    finally:
        temp_path.unlink(missing_ok=True)
    print(f"路线共 {len(route_ids)} 个不同车道，已写入 {output}")


if __name__ == "__main__":
    main()
