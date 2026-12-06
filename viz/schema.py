"""Validation of the read-only simulation replay schema, version 1.0."""
from __future__ import annotations

import math


def validate_trace(trace):
    """Validate all viewer inputs and reject nonfinite values before export."""
    def require(condition):
        if not condition:
            raise ValueError("invalid replay schema")

    def number(value):
        return type(value) in (int, float) and math.isfinite(value)

    def vector(value, size, predicate=number):
        return isinstance(value, list) and len(value) == size and all(predicate(x) for x in value)

    def finite(value):
        if type(value) is float:
            require(math.isfinite(value))
        elif isinstance(value, list):
            for item in value:
                finite(item)
        elif isinstance(value, dict):
            for item in value.values():
                finite(item)

    require(isinstance(trace, dict) and trace.get('format') == 'hivemorph-replay'
            and trace.get('schema_version') == '1.0')
    require(trace.get('source') in ('robust', 'hybrid'))
    period = trace.get('sample_period_s')
    require(number(period) and .04 <= period <= .05)
    frames = trace.get('frames')
    require(isinstance(frames, list) and 0 < len(frames) <= 100000)
    finite(trace)
    previous = None
    for frame in frames:
        require(isinstance(frame, dict) and number(frame.get('time_s')) and frame['time_s'] >= 0)
        time = frame['time_s']
        if previous is not None:
            require(abs(time - previous - period) < 1e-8)
        previous = time
        drones = frame.get('drones')
        require(isinstance(drones, list) and 1 <= len(drones) <= 8)
        ids = set()
        for drone in drones:
            require(isinstance(drone, dict) and isinstance(drone.get('id'), str) and drone['id']
                    and drone['id'] not in ids and vector(drone.get('position_m'), 3)
                    and vector(drone.get('quaternion'), 4)
                    and vector(drone.get('estimated_rotor_efficiency'), 4))
            ids.add(drone['id'])
        n = len(drones)
        truth = frame.get('visualization_ground_truth')
        require(isinstance(truth, dict) and vector(truth.get('positions_m'), n, lambda p: vector(p, 3)))
        for grid, is_rbf in ((truth.get('wind_grid'), False), (frame.get('rbf_grid'), True)):
            require(isinstance(grid, list) and len(grid) <= 100)
            for point in grid:
                require(isinstance(point, dict) and vector(point.get('position_m'), 3)
                        and vector(point.get('acceleration_m_s2'), 3))
                if is_rbf:
                    require(vector(point.get('variance'), 3, lambda x: number(x) and x >= 0)
                            and vector(point.get('used_axis'), 3, lambda x: type(x) is int and 0 <= x <= 48))
        anchors = frame.get('anchors')
        require(isinstance(anchors, list) and len(anchors) <= 48)
        for anchor in anchors:
            require(isinstance(anchor, dict) and type(anchor.get('owner')) is int and 0 <= anchor['owner'] < n
                    and vector(anchor.get('position_m'), 3) and number(anchor.get('timestamp_s'))
                    and number(anchor.get('gamma')) and 0 <= anchor['gamma'] <= 1
                    and vector(anchor.get('valid_axis'), 3, lambda x: type(x) is bool))
            values = anchor.get('residual_m_s2')
            require(isinstance(values, list) and len(values) == 3 and all(
                number(v) if valid else v is None for v, valid in zip(values, anchor['valid_axis'])))
        edges = frame.get('authenticated_edges')
        require(isinstance(edges, list) and len(edges) <= 1000)
        for edge in edges:
            require(isinstance(edge, dict) and edge.get('sender') in ids and edge.get('recipient') in ids
                    and edge['sender'] != edge['recipient'] and type(edge.get('sequence')) is int
                    and edge['sequence'] >= 0 and number(edge.get('received_time_s'))
                    and 0 <= edge['received_time_s'] <= time + 1e-8)
        diagnostics = frame.get('hybrid_diagnostics')
        require(isinstance(diagnostics, list) and len(diagnostics) == n)
        for diag in diagnostics:
            if diag is None:
                continue
            require(isinstance(diag, dict))
            for key in ('largest', 'critical', 'effective'):
                require(vector(diag.get(key), 3))
            for key in ('degree', 'gamma', 'suspicious', 'pending_scout'):
                require(vector(diag.get(key), n))
            for key in ('regime', 'dirichlet'):
                require(vector(diag.get(key), 3, lambda row, n=n: vector(row, n)))
            require(type(diag.get('anchors')) is int and 0 <= diag['anchors'] <= 48
                    and number(diag.get('processed_time_s')))
    return trace
