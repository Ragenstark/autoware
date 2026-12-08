"""Generate candidate turn_direction tags for the Campus Ost LocalCartesian map."""

import argparse
from collections import Counter
import csv
from pathlib import Path
import xml.etree.ElementTree as ET

import lanelet2
import numpy as np
import yaml


def gate(lane, index):
    """Directed cross-section, using the actual left and right boundary node IDs."""
    return lane.leftBound[index].id, lane.rightBound[index].id


def heading_change(points):
    distance = np.r_[0, np.cumsum(np.linalg.norm(np.diff(points, axis=0), axis=1))]
    length = distance[-1]
    window = min(5, length / 3)
    entry = np.array([np.interp(window, distance, axis) for axis in points.T]) - points[0]
    exit_ = points[-1] - np.array([np.interp(length - window, distance, axis) for axis in points.T])
    if min(np.linalg.norm(entry), np.linalg.norm(exit_)) < 0.01:
        return None
    cross = entry[0] * exit_[1] - entry[1] * exit_[0]
    return float(np.degrees(np.arctan2(cross, entry @ exit_)))


def classify(lane, angle, branch):
    if 'turn_direction' in lane.attributes:
        return lane.attributes['turn_direction'], 'existing'
    if 'lanelet_checker_problem' in lane.attributes or angle is None:
        return '', 'review_geometry'
    if not branch:
        return '', 'review_curve' if abs(angle) >= 20 else 'no_junction_evidence'
    if abs(angle) <= 15:
        return 'straight', 'candidate'
    if 35 <= abs(angle) <= 135:
        return ('left' if angle > 0 else 'right'), 'candidate'
    return '', 'review_angle'


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('map', type=Path)
    args = parser.parse_args()
    source = args.map
    config = yaml.safe_load(source.with_name('map_projector_info.yaml').read_text())
    if config['projector_type'] != 'LocalCartesian':
        parser.error('This script expects a LocalCartesian map.')
    origin = config['map_origin']
    projector = lanelet2.projection.LocalCartesianProjector(
        lanelet2.io.Origin(origin['latitude'], origin['longitude'], origin['altitude'])
    )
    network = lanelet2.io.load(str(source), projector)
    lanes = sorted((l for l in network.laneletLayer if 'subtype' in l.attributes and l.attributes['subtype'] == 'road'),
                   key=lambda l: l.id)
    starts = Counter(gate(l, 0) for l in lanes)
    ends = Counter(gate(l, -1) for l in lanes)
    tree = ET.parse(source)
    relations = {int(r.get('id')): r for r in tree.findall('relation')}
    rows = []
    for lane in lanes:
        start, end = gate(lane, 0), gate(lane, -1)
        angle = heading_change(np.array([(p.x, p.y) for p in lane.centerline]))
        direction, status = classify(lane, angle, starts[start] > 1 or ends[end] > 1)
        if status == 'candidate':
            ET.SubElement(relations[lane.id], 'tag', k='turn_direction', v=direction)
        rows.append((lane.id, None if angle is None else round(angle, 2), starts[start],
                     ends[end], direction, status))
    ET.indent(tree, space='  ')
    output = source.with_suffix('.junction-candidates.osm')
    tree.write(output, encoding='utf-8', xml_declaration=True)
    with output.with_suffix('.csv').open('w', newline='') as stream:
        writer = csv.writer(stream)
        writer.writerow(('lanelet_id', 'signed_angle_deg', 'same_entry_count', 'same_exit_count',
                         'turn_direction', 'status'))
        writer.writerows(rows)
    print(Counter((row[-1], row[-2]) for row in rows))


if __name__ == '__main__':
    main()
