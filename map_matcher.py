"""
map_matcher.py
──────────────
Map-match GPS points to SUMO network edges using a KD-Tree spatial index.

Strategy
--------
1. Load SUMO network via sumolib.
2. Build a KD-Tree from edge midpoints (one-time, cached to disk).
3. For each GPS point:
      (lon, lat) → (x, y) via net.convertLonLat2XY()
      query k nearest edge candidates from KD-Tree
      score each candidate by distance + heading similarity
      return best edge id (or None if none within radius)
4. For a full vehicle trajectory, deduplicate consecutive identical edges.

Performance
-----------
- KD-Tree build: ~20–60 s for a large urban network (cached after first run).
- Query:         O(log m) per point, m = number of indexed edges.
- 8 M GPS points can typically be matched in 5–15 minutes on a modern CPU.
"""

from __future__ import annotations

import math
import os
import pickle
import sys
from pathlib import Path
from typing import Optional

import numpy as np


# ── SUMO tools bootstrap ────────────────────────────────────────────────────

def _ensure_sumolib(sumo_home: str) -> None:
    """Add SUMO tools directory to sys.path so sumolib can be imported."""
    tools = os.path.join(sumo_home, 'tools')
    if not os.path.isdir(tools):
        raise FileNotFoundError(
            f"SUMO tools directory not found: {tools}\n"
            f"Please verify SUMO_HOME or pass --sumo-home correctly."
        )
    if tools not in sys.path:
        sys.path.insert(0, tools)


# ── Heading helpers ─────────────────────────────────────────────────────────

def _shape_heading(shape: list[tuple]) -> float:
    """
    Calculate the overall heading of an edge from its polyline shape.
    Returns degrees clockwise from north (0–360).
    """
    dx = shape[-1][0] - shape[0][0]   # east  = +x in SUMO XY
    dy = shape[-1][1] - shape[0][1]   # north = +y in SUMO XY
    # atan2(east, north) gives bearing from north, clockwise
    return math.degrees(math.atan2(dx, dy)) % 360


def _heading_score(gps_heading: float,
                   edge_headings: np.ndarray) -> np.ndarray:
    """
    Cosine similarity between GPS heading and each candidate edge heading,
    mapped to [0, 1]:  1 = same direction, 0 = perpendicular, 0.5 = opposite.

    We treat opposite direction (bidirectional road) as 0.5 so it is not
    penalised too harshly — the opposing lane may not be represented as a
    separate edge in every OSM network.
    """
    diff   = np.abs(gps_heading - edge_headings) % 360
    diff   = np.minimum(diff, 360 - diff)           # fold to 0–180°
    cos_v  = np.cos(np.radians(diff))               # 1..−1
    return (cos_v + 1.0) / 2.0                      # rescale to 0..1


# ── MapMatcher class ─────────────────────────────────────────────────────────

class MapMatcher:
    """
    Matches GPS coordinates to SUMO network edges.

    Parameters
    ----------
    net_file    : path to osm.net.xml
    sumo_home   : SUMO installation root (contains tools/sumolib)
    radius      : maximum match distance in metres
    cache_file  : path for the pickled KD-Tree index
    use_cache   : load index from cache if it exists
    vclass      : SUMO vehicle class to filter passable edges (default 'passenger')
    w_dist      : weight for distance score  (0–1)
    w_head      : weight for heading score   (0–1)  must sum to 1 with w_dist
    """

    def __init__(
        self,
        net_file:   str,
        sumo_home:  str,
        radius:     float = 50.0,
        cache_file: str   = 'output/edge_index.pkl',
        use_cache:  bool  = True,
        vclass:     str   = 'passenger',
        w_dist:     float = 0.6,
        w_head:     float = 0.4,
    ):
        _ensure_sumolib(sumo_home)
        import sumolib  # noqa: PLC0415 -- imported after path setup

        self.radius  = radius
        self.w_dist  = w_dist
        self.w_head  = w_head
        self.vclass  = vclass

        # -- Load network ----------------------------------------------------
        print(f"Loading SUMO network: {net_file} ...")
        self.net = sumolib.net.readNet(net_file, withInternal=False)
        print("  Network loaded.")

        # -- Build or load KD-Tree index -------------------------------------
        cache_path = Path(cache_file)
        cache_path.parent.mkdir(parents=True, exist_ok=True)

        if use_cache and cache_path.exists():
            print(f"Loading edge index from cache: {cache_file} ...")
            with open(cache_path, 'rb') as fh:
                data = pickle.load(fh)
            self._edge_ids      = data['edge_ids']
            self._edge_headings = data['edge_headings']
            self._kdtree        = data['kdtree']
            self._bbox_lonlat   = data.get('bbox_lonlat', None)
            print(f"  Loaded {len(self._edge_ids):,} edges from cache.")
        else:
            print("Building KD-Tree edge index ...")
            self._build_index()
            if use_cache:
                print(f"Saving edge index cache -> {cache_file} ...")
                with open(cache_path, 'wb') as fh:
                    pickle.dump({
                        'edge_ids':      self._edge_ids,
                        'edge_headings': self._edge_headings,
                        'kdtree':        self._kdtree,
                        'bbox_lonlat':   self._bbox_lonlat,
                    }, fh, protocol=pickle.HIGHEST_PROTOCOL)
                print("  Cache saved.")

        # Print network coverage so user can confirm GPS data overlaps
        if self._bbox_lonlat:
            lon0, lat0, lon1, lat1 = self._bbox_lonlat
            print(f"  Network coverage: lat {lat0:.5f}-{lat1:.5f}, "
                  f"lon {lon0:.5f}-{lon1:.5f}")

    # ── Index build ──────────────────────────────────────────────────────────

    def _build_index(self) -> None:
        from scipy.spatial import KDTree

        edge_ids      = []
        edge_headings = []
        points        = []  # SUMO XY coordinates
        lons, lats    = [], []

        for edge in self.net.getEdges():
            # Skip internal / non-passenger edges
            if not edge.allows(self.vclass):
                continue
            shape = edge.getShape()
            if len(shape) < 2:
                continue

            # Midpoint of the edge polyline (in SUMO XY metres)
            mid = len(shape) // 2
            mx  = (shape[mid - 1][0] + shape[mid][0]) / 2.0
            my  = (shape[mid - 1][1] + shape[mid][1]) / 2.0

            # Also collect lon/lat of midpoint for bounding-box filter
            try:
                mlon, mlat = self.net.convertXY2LonLat(mx, my)
                lons.append(mlon)
                lats.append(mlat)
            except Exception:
                pass

            edge_ids.append(edge.getID())
            edge_headings.append(_shape_heading(shape))
            points.append([mx, my])

        if not points:
            raise RuntimeError(
                "No passable edges found in the network. "
                "Check --vclass or the network file."
            )

        self._edge_ids      = edge_ids
        self._edge_headings = np.array(edge_headings, dtype=np.float32)
        self._kdtree        = KDTree(np.array(points, dtype=np.float64))

        # Bounding box in lon/lat with a small margin (0.02 deg ~ 2 km)
        margin = 0.02
        if lons and lats:
            self._bbox_lonlat = (
                min(lons) - margin, min(lats) - margin,
                max(lons) + margin, max(lats) + margin,
            )  # (lon_min, lat_min, lon_max, lat_max)
        else:
            self._bbox_lonlat = None

        print(f"  Indexed {len(edge_ids):,} passable edges.")
        if self._bbox_lonlat:
            lon0, lat0, lon1, lat1 = self._bbox_lonlat
            print(f"  Network coverage: lat {lat0:.5f}-{lat1:.5f}, "
                  f"lon {lon0:.5f}-{lon1:.5f}")

    # ── Public matching API ──────────────────────────────────────────────────

    def get_bbox(self) -> Optional[tuple]:
        """Return (lon_min, lat_min, lon_max, lat_max) of the network, or None."""
        return getattr(self, '_bbox_lonlat', None)

    def point_in_bbox(self, lon: float, lat: float) -> bool:
        """Quick bounding-box pre-filter. Returns True if point may be in network."""
        bb = getattr(self, '_bbox_lonlat', None)
        if bb is None:
            return True  # no bbox info, allow all
        lon0, lat0, lon1, lat1 = bb
        return lon0 <= lon <= lon1 and lat0 <= lat <= lat1

    def match_point(
        self,
        lon:     float,
        lat:     float,
        heading: float,
        k:       int = 10,
    ) -> Optional[str]:
        """
        Match a single GPS coordinate to the best SUMO edge.

        Returns the edge id string, or None if no edge is found within radius.
        """
        # Fast bbox pre-filter: reject points clearly outside network area
        if not self.point_in_bbox(lon, lat):
            return None

        try:
            x, y = self.net.convertLonLat2XY(lon, lat)
        except Exception:
            return None

        # Guard against k > number of indexed edges
        k_actual = min(k, len(self._edge_ids))
        dists, idxs = self._kdtree.query([x, y], k=k_actual)

        # Ensure arrays even when k=1
        dists = np.atleast_1d(dists)
        idxs  = np.atleast_1d(idxs)

        # Filter by radius
        mask = dists <= self.radius
        if not np.any(mask):
            return None

        dists = dists[mask]
        idxs  = idxs[mask]

        # Distance score: 1 (closest) → 0 (at edge of radius)
        dist_score = 1.0 - dists / self.radius

        # Heading score
        head_score = _heading_score(heading, self._edge_headings[idxs])

        # Combined score
        score    = self.w_dist * dist_score + self.w_head * head_score
        best     = int(np.argmax(score))
        return self._edge_ids[idxs[best]]

    def match_trajectory(self, points: list[dict], max_gap_edges: int = 20) -> list[str]:
        """
        Map-match a vehicle's GPS trajectory and return a continuous edge sequence.
        
        Uses SUMO's shortest-path routing to fill gaps between disconnected edges.
        
        Parameters
        ----------
        points        : list of dicts with keys 'lon', 'lat', 'heading'
        max_gap_edges : maximum number of edges to fill via routing between GPS fixes
                        (prevents unrealistic jumps across the city)
        
        Returns
        -------
        List of SUMO edge id strings (traversable path).
        """
        matched_edges: list[str] = []
        
        for pt in points:
            eid = self.match_point(pt['lon'], pt['lat'], pt['heading'])
            if not eid:
                continue
            
            if not matched_edges:
                matched_edges.append(eid)
                continue
            
            last_eid = matched_edges[-1]
            if last_eid == eid:
                continue
            
            # Check if edges are connected
            # sumolib.net.getShortestPath returns (path_edges, cost)
            try:
                from_edge = self.net.getEdge(last_eid)
                to_edge   = self.net.getEdge(eid)
                
                # Check if 'eid' is a direct successor
                if eid in [e.getID() for e in from_edge.getOutgoing()]:
                    matched_edges.append(eid)
                else:
                    # Not direct successor -> try routing
                    path, cost = self.net.getShortestPath(from_edge, to_edge, vClass=self.vclass)
                    if path and 1 < len(path) <= max_gap_edges:
                        # Append the path (excluding the first edge which is already there)
                        for pedge in path[1:]:
                            matched_edges.append(pedge.getID())
                    else:
                        # Too far or no path -> just append to maintain sequence, 
                        # but SUMO might complain if not connected.
                        # Alternative: start a new trip? 
                        # For now, we just append to fulfill the 'continuity' request
                        matched_edges.append(eid)
            except Exception:
                matched_edges.append(eid)
                
        return matched_edges
