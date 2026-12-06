#!/usr/bin/env python3
"""Campus circulation graph from the scene's corridors, exported for the Nav2 Route Server.

Nodes: crossings of corridor centrelines and one access node per station. Edges: consecutive
nodes along each centreline (both directions) plus station accesses. Every edge is validated by
sweeping the robot footprint plus clearance against the scene geometry; failing edges are
dropped and reported. Costs: length, plus a penalty on capacity-1 rack aisles so main corridors are
preferred. Output: a GeoJSON graph in the MAP frame (through the verified registration) and a
JSON summary. Usage: build_campus_graph.py --registration campus_registration.json --output graph.geojson
"""
import argparse
import json
import math
from pathlib import Path
from atlas_scene.scene import Scene

# The generator lives in amr_route_planner.campus_graph (Phase 8.2), shared with the mission pipeline.
from amr_route_planner.campus_graph import build  # noqa: E402


def to_geojson(nodes, edges, registration):
    ids = {name: i for i, name in enumerate(nodes)}

    def to_map(p):
        c, s = math.cos(registration['yaw']), math.sin(registration['yaw'])
        return [c*p[0]-s*p[1]+registration['x'], s*p[0]+c*p[1]+registration['y']]
    features = [{'type': 'Feature', 'properties': {'id': ids[n], 'frame': 'map', 'name': n, 'kind': v['kind']},
                 'geometry': {'type': 'Point', 'coordinates': to_map(v['xy'])}} for n, v in nodes.items()]
    offset = len(nodes)
    for e in edges:
        features.append({'type': 'Feature', 'properties': {
            'id': offset+e['id'], 'startid': ids[e['source']], 'endid': ids[e['target']],
            'metadata': {'corridor': e['corridor'], 'length_m': round(e['length'], 3)},
            'cost': round(e['cost'], 3), 'overridable': False},
            'geometry': {'type': 'MultiLineString', 'coordinates': [[to_map(nodes[e['source']]['xy']), to_map(nodes[e['target']]['xy'])]]}})
    return {'type': 'FeatureCollection', 'name': 'atlas_campus_graph', 'crs': {'type': 'name', 'properties': {'name': 'urn:ogc:def:crs:EPSG::3857'}},
            'date_generated': 'deterministic', 'features': features}


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--registration', required=True, type=Path)
    p.add_argument('--output', required=True, type=Path)
    a = p.parse_args()
    registration = json.loads(a.registration.read_text())
    if not registration.get('verified'):
        raise SystemExit('registration not verified')
    nodes, edges, rejected, stations = build(Scene.load())
    a.output.write_text(json.dumps(to_geojson(nodes, edges, registration['transform']), indent=1)+'\n')
    summary = {'nodes': len(nodes), 'directed_edges': len(edges), 'rejected_connections': rejected,
               'stations': {k: v for k, v in stations.items() if '__' not in k},
               'node_ids': {n: i for i, n in enumerate(nodes)}}
    a.output.with_suffix('.summary.json').write_text(json.dumps(summary, indent=1)+'\n')
    print(json.dumps({k: summary[k] if k != 'node_ids' else len(summary[k]) for k in summary if k != 'stations'}))


if __name__ == '__main__':
    main()
