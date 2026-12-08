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


def read_route_ids(bag):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id="mcap"),
                rosbag2_py.ConverterOptions("", ""))
    reader.set_filter(rosbag2_py.StorageFilter(topics=[ROUTE]))
    # Preserve the order of first appearance when the mission route is updated.
    route_ids = {}
    while reader.has_next():
        _, data, _ = reader.read_next()
        route = deserialize_message(data, LaneletRoute)
        for segment in route.segments:
            route_ids[segment.preferred_primitive.id] = None
    if not route_ids:
        raise ValueError(f"{bag} 中没有包含车道段的 {ROUTE} 消息")
    return list(route_ids)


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
    route_ids = read_route_ids(args.bag)
    missing = set(route_ids).difference(lanes)
    if missing:
        parser.error(f"地图中找不到路线车道 {sorted(missing)}")
    starts = np.array([lane["centerline"][0] for lane in lanes.values()])
    ends = np.array([lane["centerline"][-1] for lane in lanes.values()])
    tree = ET.parse(args.map)
    relations = {int(r.get("id")): r for r in tree.findall("relation")}
    for lane_id in route_ids:
        relation = relations[lane_id]
        if relation.find("tag[@k='turn_direction']") is not None:
            continue
        points = lanes[lane_id]["centerline"]
        shared_start = np.count_nonzero(np.linalg.norm(starts - points[0], axis=1) < 0.5) > 1
        shared_end = np.count_nonzero(np.linalg.norm(ends - points[-1], axis=1) < 0.5) > 1
        angle = heading_change(points)
        if (shared_start or shared_end) and angle is not None and 35 <= abs(angle) <= 135:
            direction = "left" if angle > 0 else "right"
            ET.SubElement(relation, "tag", k="turn_direction", v=direction)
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
