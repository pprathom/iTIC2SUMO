"""
route_builder.py
────────────────
Write SUMO-compatible route/trip XML files from matched vehicle trajectories.

Output files (one pair per date)
─────────────────────────────────
  output_DDMMYY.rou.xml    — full routes  (usable directly with sumo / sumo-gui)
  output_DDMMYY.trips.xml  — origin–destination trips (usable with duarouter)

Depart time
───────────
  depart = seconds elapsed since 00:00:00 Thailand Time (UTC+7) of the recording date.
  e.g. GPS timestamp 17:00:00 UTC (which is 00:00:00 ICT next day):
       anchor = 00:00:00 ICT
       depart = 0 s

Vehicle type
────────────
  A single <vType> entry named after the --vtype argument is written at the top
  of each .rou.xml file.  Individual vehicles reference it via type="<vtype>".
  departSpeed is set to the actual speed at the first GPS fix (in m/s).
  Note: Ensure your SUMO network is built with --left-hand for Thailand.
"""

from __future__ import annotations

import os
from datetime import datetime, timezone
from typing import Any


# ── XML helpers ──────────────────────────────────────────────────────────────

def _xml_attr(value: Any) -> str:
    """Escape special XML characters in attribute values."""
    return str(value).replace('&', '&amp;').replace('"', '&quot;')


def _anchor_seconds(timestamp: datetime) -> float:
    """
    Return seconds elapsed since 00:00:00 Thailand Time (UTC+7) of the timestamp's date.
    Always non-negative.
    """
    from datetime import timedelta
    # Convert UTC timestamp to Thailand Time (ICT = UTC+7)
    ict_time = timestamp + timedelta(hours=7)
    
    # Anchor at 00:00:00 of the Thailand local day
    anchor = datetime(
        ict_time.year, ict_time.month, ict_time.day,
        0, 0, 0, tzinfo=timezone.utc # Use utc as a dummy tz for calculation
    )
    # Re-wrap ict_time with same dummy tz to calculate diff correctly
    ict_calc = datetime(
        ict_time.year, ict_time.month, ict_time.day,
        ict_time.hour, ict_time.minute, ict_time.second,
        tzinfo=timezone.utc
    )
    return max(0.0, (ict_calc - anchor).total_seconds())


# ── Public writers ───────────────────────────────────────────────────────────

def write_rou_xml(
    filepath:    str,
    date_key:    str,
    vehicles:    list[dict],
    vtype:       str  = 'car',
    max_speed:   float = 55.56,   # m/s ≈ 200 km/h — network speed limit applies
    accel:       float = 2.6,
    decel:       float = 4.5,
    sigma:       float = 0.5,
    length:      float = 5.0,
    min_edges:   int   = 1,
) -> int:
    """
    Write a SUMO .rou.xml file for all vehicles on a given date.

    Parameters
    ----------
    filepath   : output file path
    date_key   : 'DDMMYY' string — used in id attributes
    vehicles   : list of vehicle dicts (see gps2sumo.py for structure)
    vtype      : vehicle type name
    max_speed  : vType maxSpeed in m/s
    min_edges  : minimum number of matched edges to include a vehicle

    Returns
    -------
    Number of vehicles written.
    """
    written = 0
    os.makedirs(os.path.dirname(filepath) or '.', exist_ok=True)

    with open(filepath, 'w', encoding='utf-8') as fh:
        fh.write('<?xml version="1.0" encoding="UTF-8"?>\n')
        fh.write(
            '<routes xmlns:xsi="http://www.w3.org/2001/XMLSchema-instance"\n'
            '        xsi:noNamespaceSchemaLocation="http://sumo.dlr.de/xsd/routes_file.xsd">\n\n'
        )

        # ── Vehicle type ────────────────────────────────────────────────────
        fh.write(
            f'  <vType id="{_xml_attr(vtype)}"'
            f' accel="{accel}"'
            f' decel="{decel}"'
            f' sigma="{sigma}"'
            f' maxSpeed="{max_speed}"'
            f' length="{length}" />\n\n'
        )

        # ── Routes + Vehicles ───────────────────────────────────────────────
        # Sort by depart time so SUMO doesn't need to sort internally
        for v in sorted(vehicles, key=lambda x: x['depart']):
            edges = v.get('edges', [])
            if len(edges) < min_edges:
                continue

            vid        = f"{_xml_attr(v['vehicle_id'])}_{date_key}"
            route_id   = f"route_{vid}"
            edge_str   = ' '.join(edges)
            depart     = f"{v['depart']:.2f}"
            arrival    = f"{v['arrival']:.2f}"
            dept_speed = f"{v['depart_speed_ms']:.4f}"

            fh.write(
                f'  <route id="{route_id}" edges="{edge_str}" />\n'
            )
            fh.write(
                f'  <vehicle id="{vid}"'
                f' type="{_xml_attr(vtype)}"'
                f' route="{route_id}"'
                f' depart="{depart}"'
                f' arrival="{arrival}"'
                f' departLane="best"'
                f' departSpeed="{dept_speed}" />\n\n'
            )
            written += 1

        fh.write('</routes>\n')

    return written


def write_trips_xml(
    filepath:  str,
    date_key:  str,
    vehicles:  list[dict],
    vtype:     str = 'car',
    max_speed: float = 55.56,
    accel:     float = 2.6,
    decel:     float = 4.5,
    sigma:     float = 0.5,
    length:    float = 5.0,
    min_edges: int = 2,
) -> int:
    """
    Write a SUMO .trips.xml file (using <routes> root to include vType).

    Note: Using <routes> instead of <trips> allows including <vType> directly,
    making it usable as a standard route-input file for re-routing.
    """
    written = 0
    os.makedirs(os.path.dirname(filepath) or '.', exist_ok=True)

    with open(filepath, 'w', encoding='utf-8') as fh:
        fh.write('<?xml version="1.0" encoding="UTF-8"?>\n')
        fh.write(
            '<routes xmlns:xsi="http://www.w3.org/2001/XMLSchema-instance"\n'
            '        xsi:noNamespaceSchemaLocation="http://sumo.dlr.de/xsd/routes_file.xsd">\n\n'
        )

        # ── Vehicle type ────────────────────────────────────────────────────
        fh.write(
            f'  <vType id="{_xml_attr(vtype)}"'
            f' accel="{accel}"'
            f' decel="{decel}"'
            f' sigma="{sigma}"'
            f' maxSpeed="{max_speed}"'
            f' length="{length}" />\n\n'
        )

        for v in sorted(vehicles, key=lambda x: x['depart']):
            edges = v.get('edges', [])
            if len(edges) < min_edges:
                continue
            if edges[0] == edges[-1]:
                continue  # from == to is invalid for duarouter

            vid        = f"{_xml_attr(v['vehicle_id'])}_{date_key}"
            depart     = f"{v['depart']:.2f}"

            fh.write(
                f'  <trip id="{vid}"'
                f' type="{_xml_attr(vtype)}"'
                f' depart="{depart}"'
                f' from="{_xml_attr(edges[0])}"'
                f' to="{_xml_attr(edges[-1])}"'
                f' departLane="best" />\n'
            )
            written += 1

        fh.write('\n</routes>\n')

    return written


def build_vehicle_record(
    vehicle_id: str,
    points:     list[dict],
    edges:      list[str],
) -> dict:
    """
    Build the vehicle dict consumed by write_rou_xml / write_trips_xml.

    Parameters
    ----------
    vehicle_id : IMEI string
    points     : list of parsed GPS dicts (sorted by timestamp)
    edges      : matched edge id sequence

    Returns
    -------
    dict with keys: vehicle_id, depart, arrival, depart_speed_ms, edges
    """
    first = points[0]
    last  = points[-1]
    return {
        'vehicle_id':      vehicle_id,
        'depart':          _anchor_seconds(first['timestamp']),
        'arrival':         _anchor_seconds(last['timestamp']),
        'depart_speed_ms': first['speed_ms'],
        'edges':           edges,
    }
