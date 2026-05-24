"""
gps2sumo.py
-----------
Main CLI entrypoint: convert GPS probe data -> SUMO flow/route files.

Usage
-----
    python gps2sumo.py [options]

Quick start
-----------
    python gps2sumo.py --input gps-probe.txt --net osm.net.xml

Full example
------------
    python gps2sumo.py \\
        --input    gps-probe.txt    \\
        --net      osm.net.xml      \\
        --output   output           \\
        --radius   50               \\
        --min-pts  2                \\
        --vtype    car              \\
        --sumo-home "C:/Program Files (x86)/Eclipse/Sumo"

The script will:
  1. Load the SUMO network and build (or load cached) a KD-Tree edge index.
  2. Read the GPS probe file, parse each line, and accumulate records.
  3. Group records by date (DDMMYY field from GPRMC).
  4. For each date, map-match every vehicle's trajectory and write:
       output/<prefix>_DDMMYY.rou.xml
       output/<prefix>_DDMMYY.trips.xml

Set PYTHONIOENCODING=utf-8 if you see encoding errors on Windows.
"""

from __future__ import annotations

import argparse
import glob
import os
import sys
from collections import defaultdict
from itertools import islice

# ── Default SUMO_HOME ────────────────────────────────────────────────────────
DEFAULT_SUMO_HOME = r"C:\Program Files (x86)\Eclipse\Sumo"


# ── Argument parser ──────────────────────────────────────────────────────────

def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        prog='gps2sumo',
        description='Convert GPS probe data (NMEA GPRMC) to SUMO route/flow files.',
        formatter_class=argparse.ArgumentDefaultsHelpFormatter,
    )
    p.add_argument('--input', nargs='+', default=['gps-probe.txt'],
                   metavar='FILE',
                   help='GPS probe input file(s). Accepts multiple paths and '
                        'glob patterns, e.g. --input udp.log.* log2.txt')
    p.add_argument('--net',       default='osm.net.xml',
                   help='SUMO network file (osm.net.xml)')
    p.add_argument('--output',    default='output',
                   help='Output directory')
    p.add_argument('--prefix',    default='output',
                   help='Output filename prefix (e.g. "myrun" → myrun_050526.rou.xml)')
    p.add_argument('--sumo-home', default=os.environ.get('SUMO_HOME', DEFAULT_SUMO_HOME),
                   help='SUMO installation root (contains tools/sumolib)')
    p.add_argument('--radius',    type=float, default=50.0,
                   help='Map-match search radius in metres')
    p.add_argument('--min-pts',   type=int,   default=2,
                   help='Minimum GPS points per vehicle per date to include')
    p.add_argument('--vtype',     default='car',
                   help='SUMO vehicle type name in output XML')
    p.add_argument('--vclass',    default='passenger',
                   help='SUMO vehicle class used to filter passable edges')
    p.add_argument('--w-dist',    type=float, default=0.6,
                   help='Map-match weight for distance score (0–1)')
    p.add_argument('--w-head',    type=float, default=0.4,
                   help='Map-match weight for heading score (0–1)')
    p.add_argument('--cache',     default=None,
                   help='Path for KD-Tree cache file (default: <output>/edge_index.pkl)')
    p.add_argument('--no-cache',  action='store_true',
                   help='Rebuild KD-Tree index even if cache exists')
    p.add_argument('--chunk',     type=int, default=50_000,
                   help='Lines to read per chunk (tunes memory vs. speed)')
    p.add_argument('--max-gap',   type=int, default=1200,
                   help='Maximum time gap (seconds) between GPS points before '
                        'splitting into a new trip (default: 1200s/20m)')
    p.add_argument('--min-speed', type=float, default=5.0,
                   help='Filter out GPS records with speed < this value (km/h) '
                        'to ignore stationary/noisy data (default: 5.0)')
    p.add_argument('--no-trips',  action='store_true',
                   help='Skip writing .trips.xml files')
    p.add_argument('--quiet',     action='store_true',
                   help='Suppress progress output')
    return p


def _resolve_inputs(patterns: list[str]) -> list[str]:
    """
    Expand glob patterns and return a sorted, deduplicated list of file paths.
    Raises SystemExit if any pattern matches no files.
    """
    resolved = []
    missing  = []
    for pattern in patterns:
        matches = sorted(glob.glob(pattern))
        if matches:
            for m in matches:
                if m not in resolved:
                    resolved.append(m)
        else:
            # Treat as a literal path (glob found nothing)
            missing.append(pattern)
    if missing:
        for p in missing:
            print(f"[ERROR] Input file not found: {p}")
        sys.exit(1)
    return resolved


def _iter_all_files(filepaths: list[str], chunk_size: int):
    """
    Yield (filepath, chunk) tuples across all input files in order.
    Each chunk is a list of raw text lines.
    """
    for filepath in filepaths:
        with open(filepath, 'r', encoding='utf-8', errors='replace') as fh:
            while True:
                chunk = list(islice(fh, chunk_size))
                if not chunk:
                    break
                yield filepath, chunk


# ── Main pipeline ────────────────────────────────────────────────────────────

def main(args: argparse.Namespace) -> None:
    # ── 0. Imports (deferred so --help works without sumolib) ───────────────
    try:
        from tqdm import tqdm
        _tqdm = True
    except ImportError:
        _tqdm = False

    from gps_parser   import parse_line
    from map_matcher   import MapMatcher
    from route_builder import write_rou_xml, write_trips_xml, build_vehicle_record

    quiet = args.quiet

    def log(msg: str) -> None:
        if not quiet:
            print(msg)

    # ── 1. Validate inputs ---------------------------------------------------
    input_files = _resolve_inputs(args.input)
    log(f"Input files ({len(input_files)}):")
    for f in input_files:
        log(f"  {f}")

    if not os.path.isfile(args.net):
        sys.exit(f"[ERROR] SUMO network file not found: {args.net}")

    os.makedirs(args.output, exist_ok=True)

    cache_file = args.cache or os.path.join(args.output, 'edge_index.pkl')

    # ── 2. Load network + build / load KD-Tree ───────────────────────────────
    log("=" * 60)
    log("STEP 1/3 — Loading SUMO network & map-match index")
    log("=" * 60)

    matcher = MapMatcher(
        net_file   = args.net,
        sumo_home  = args.sumo_home,
        radius     = args.radius,
        cache_file = cache_file,
        use_cache  = not args.no_cache,
        vclass     = args.vclass,
        w_dist     = args.w_dist,
        w_head     = args.w_head,
    )

    # ── 3. Parse GPS file in chunks ──────────────────────────────────────────
    log("")
    log("=" * 60)
    log("STEP 2/3 — Parsing GPS probe data")
    log("=" * 60)

    # Structure: data[date_key][vehicle_id] = list of GPS dicts
    data: dict[str, dict[str, list[dict]]] = defaultdict(lambda: defaultdict(list))

    total_lines   = 0
    total_valid   = 0
    chunk_no      = 0
    current_file  = ''

    if _tqdm and not quiet:
        pbar = tqdm(desc="Parsing", unit=" lines", unit_scale=True,
                    total=None, dynamic_ncols=True)
    else:
        pbar = None

    file_stats: list[tuple[str, int, int]] = []  # (path, lines, valid)

    for filepath, chunk in _iter_all_files(input_files, args.chunk):
        chunk_no += 1
        # Track per-file stats
        if filepath != current_file:
            if current_file:
                # Record stats for completed file
                file_stats.append((current_file, _file_lines, _file_valid))
            current_file = filepath
            _file_lines  = 0
            _file_valid  = 0
            if pbar is not None:
                pbar.set_description(f"Parsing {os.path.basename(filepath)}")
            elif not quiet:
                log(f"  Reading: {filepath}")

        for line in chunk:
            total_lines  += 1
            _file_lines  += 1
            record = parse_line(line)
            if record is None:
                continue
            
            # Filter out slow/stationary records to reduce GPS noise and loops
            if record['speed_kmh'] < args.min_speed:
                continue

            total_valid  += 1
            _file_valid  += 1
            data[record['date_key']][record['vehicle_id']].append(record)

        if pbar is not None:
            pbar.update(len(chunk))
        elif not quiet and chunk_no % 20 == 0:
            log(f"  ... {total_lines:,} lines read, {total_valid:,} valid")

    # Record stats for the last file
    if current_file:
        file_stats.append((current_file, _file_lines, _file_valid))

    if pbar is not None:
        pbar.close()

    # Per-file summary
    if len(input_files) > 1 and not quiet:
        log("\n  Per-file summary:")
        for fpath, flines, fvalid in file_stats:
            fpct = fvalid / flines * 100 if flines else 0
            log(f"    {os.path.basename(fpath):40s}  "
                f"{flines:>8,} lines  {fvalid:>8,} valid ({fpct:.1f}%)")

    pct = total_valid / total_lines * 100 if total_lines else 0.0
    log(f"\n  Total: {total_lines:,} lines → {total_valid:,} valid ({pct:.1f}%)")
    log(f"  Dates found: {sorted(data.keys())}")

    if not data:
        sys.exit("[ERROR] No valid GPS records found. Check input file format.")

    # ── 4. Sort each vehicle's points by timestamp ───────────────────────────
    log("\nSorting trajectories …")
    for date_key, vehicles in data.items():
        for vid in vehicles:
            vehicles[vid].sort(key=lambda r: r['timestamp'])

    # ── 5. Map-match & write output per date ─────────────────────────────────
    log("")
    log("=" * 60)
    log("STEP 3/3 — Map-matching & writing SUMO output")
    log("=" * 60)

    grand_total_vehicles = 0
    grand_total_written  = 0

    for date_key in sorted(data.keys()):
        vehicles_in_date = data[date_key]
        n_vehicles       = len(vehicles_in_date)

        # Convert DDMMYY → readable date for display
        try:
            dd, mm, yy = date_key[0:2], date_key[2:4], date_key[4:6]
            display_date = f"20{yy}-{mm}-{dd}"
        except Exception:
            display_date = date_key

        log(f"\n  Date {display_date} ({date_key}): {n_vehicles:,} vehicles")

        # ── Map-match all vehicles for this date ────────────────────────────
        vehicle_records: list[dict] = []

        if _tqdm and not quiet:
            veh_iter = tqdm(vehicles_in_date.items(),
                            desc=f"  Matching {date_key}",
                            unit=" veh", total=n_vehicles, dynamic_ncols=True)
        else:
            veh_iter = vehicles_in_date.items()

        skipped = 0
        for vehicle_id, points in veh_iter:
            # 1. Split points into trip segments based on time gap
            segments: list[list[dict]] = []
            if points:
                current_segment = [points[0]]
                for i in range(1, len(points)):
                    gap = (points[i]['timestamp'] - points[i-1]['timestamp']).total_seconds()
                    if gap > args.max_gap:
                        segments.append(current_segment)
                        current_segment = []
                    current_segment.append(points[i])
                segments.append(current_segment)

            # 2. Process each segment as a separate vehicle/trip
            for seg_idx, segment in enumerate(segments):
                # Filter minimum GPS points per segment
                if len(segment) < args.min_pts:
                    continue

                edges = matcher.match_trajectory(segment)
                if not edges:
                    continue

                # Append index to ID if multiple segments
                seg_id = f"{vehicle_id}_{seg_idx}" if len(segments) > 1 else vehicle_id
                
                rec = build_vehicle_record(seg_id, segment, edges)
                vehicle_records.append(rec)

        if not vehicle_records:
            skipped = n_vehicles # Approximation for skipped summary if no records
        else:
            # We don't track skipped per segment exactly in the old summary style,
            # but we can count unique vehicles that yielded at least one match.
            matched_vids = {r['vehicle_id'].split('_')[0] for r in vehicle_records}
            skipped = n_vehicles - len(matched_vids)

        if _tqdm and not quiet and hasattr(veh_iter, 'close'):
            veh_iter.close()

        grand_total_vehicles += n_vehicles
        log(f"    Matched: {len(vehicle_records):,}, skipped: {skipped:,}")

        if not vehicle_records:
            log(f"    [!] No vehicles to write for {date_key}, skipping.")
            continue

        # ── Write .rou.xml ──────────────────────────────────────────────────
        rou_path = os.path.join(args.output, f"{args.prefix}_{date_key}.rou.xml")
        n_rou    = write_rou_xml(
            filepath  = rou_path,
            date_key  = date_key,
            vehicles  = vehicle_records,
            vtype     = args.vtype,
        )
        log(f"    → {rou_path}  ({n_rou:,} vehicles)")

        # ── Write .trips.xml ────────────────────────────────────────────────
        if not args.no_trips:
            trips_path = os.path.join(args.output, f"{args.prefix}_{date_key}.trips.xml")
            n_trips    = write_trips_xml(
                filepath  = trips_path,
                date_key  = date_key,
                vehicles  = vehicle_records,
                vtype     = args.vtype,
            )
            log(f"    → {trips_path}  ({n_trips:,} trips)")

        grand_total_written += n_rou

    # ── 6. Final summary ─────────────────────────────────────────────────────
    log("")
    log("=" * 60)
    log(f"Done!  {grand_total_written:,} vehicles written across "
        f"{len(data)} date(s).")
    log(f"Output directory: {os.path.abspath(args.output)}")
    log("=" * 60)


# ── Entry point ──────────────────────────────────────────────────────────────

if __name__ == '__main__':
    parser = build_parser()
    args   = parser.parse_args()

    # Validate weight sum
    if abs((args.w_dist + args.w_head) - 1.0) > 1e-6:
        parser.error(f"--w-dist ({args.w_dist}) + --w-head ({args.w_head}) must equal 1.0")

    main(args)
