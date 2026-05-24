"""
diagnose.py  —  ตรวจว่า parsing และ map-matching ทำงานถูกต้องไหม
รัน: python diagnose.py --input udp.log.2026-05-06 --net Victorymonument.osm.net.xml
"""
import argparse, os, sys

DEFAULT_SUMO_HOME = r"C:\Program Files (x86)\Eclipse\Sumo"

p = argparse.ArgumentParser()
p.add_argument('--input', default='udp.log.2026-05-06')
p.add_argument('--net',   default='Victorymonument.osm.net.xml')
p.add_argument('--sumo-home', default=os.environ.get('SUMO_HOME', DEFAULT_SUMO_HOME))
p.add_argument('--lines', type=int, default=500, help='lines to sample')
args = p.parse_args()

# ── 1. Parse sample lines ────────────────────────────────────────────────────
from gps_parser import parse_line

print(f"\n=== STEP 1: Parsing first {args.lines} lines of '{args.input}' ===")
records  = []
failed   = []
raw_lines = []
with open(args.input, 'r', encoding='utf-8', errors='replace') as fh:
    for i, line in enumerate(fh):
        if i >= args.lines:
            break
        raw_lines.append(line.rstrip())
        r = parse_line(line)
        if r:
            records.append(r)
        else:
            failed.append((i+1, line.rstrip()))

print(f"  Parsed OK : {len(records)}")
print(f"  Failed    : {len(failed)}")

if records:
    r0 = records[0]
    print(f"\n  First valid record:")
    print(f"    vehicle_id : {r0['vehicle_id']}")
    print(f"    timestamp  : {r0['timestamp']}")
    print(f"    date_key   : {r0['date_key']}")
    print(f"    lat / lon  : {r0['lat']:.6f} / {r0['lon']:.6f}")
    print(f"    speed_kmh  : {r0['speed_kmh']:.2f}")
    print(f"    heading    : {r0['heading']:.2f}")
else:
    print("\n  [FAIL] No records parsed!")
    print("  First 3 raw lines:")
    for ln, txt in zip(range(3), raw_lines):
        print(f"    line {ln+1}: {txt[:120]}")
    sys.exit(1)

if failed:
    print(f"\n  Sample of failed lines:")
    for lineno, txt in failed[:5]:
        print(f"    line {lineno}: {txt[:120]}")

# ── 2. Map-match sample points ───────────────────────────────────────────────
print(f"\n=== STEP 2: Map-matching first {min(10, len(records))} records ===")

sys.path.insert(0, os.path.join(args.sumo_home, 'tools'))
from map_matcher import MapMatcher

cache = 'victory-output/edge_index.pkl'
matcher = MapMatcher(
    net_file   = args.net,
    sumo_home  = args.sumo_home,
    cache_file = cache,
    use_cache  = os.path.exists(cache),
    radius     = 50.0,
)

matched = 0
unmatched = 0
for r in records[:10]:
    edge = matcher.match_point(r['lon'], r['lat'], r['heading'])
    status = f"-> {edge}" if edge else "-> NONE (outside radius or no passable edge)"
    print(f"  ({r['lat']:.5f}, {r['lon']:.5f}) hdg={r['heading']:.1f}  {status}")
    if edge:
        matched += 1
    else:
        unmatched += 1

print(f"\n  Matched: {matched}/10, Unmatched: {unmatched}/10")
if unmatched == 10:
    print("\n  [WARN] All points unmatched!")
    print("  Possible causes:")
    print("    1. GPS coordinates are outside the network coverage area.")
    print("       Network covers Victory Monument area, but GPS data may be elsewhere.")
    print("    2. Try increasing --radius (e.g. --radius 100 or --radius 200).")
    print("    3. Check if osm.net.xml covers the lat/lon range of the data.")
    
    # Show bounding box of sample points
    lats = [r['lat'] for r in records]
    lons = [r['lon'] for r in records]
    print(f"\n  GPS bounding box (sample {len(records)} records):")
    print(f"    lat: {min(lats):.5f} – {max(lats):.5f}")
    print(f"    lon: {min(lons):.5f} – {max(lons):.5f}")

# ── 3. Count unique vehicles & dates in full file ────────────────────────────
print(f"\n=== STEP 3: Quick scan of full file for vehicles & dates ===")
from collections import defaultdict
vehicles_by_date = defaultdict(set)
total = 0
valid = 0
with open(args.input, 'r', encoding='utf-8', errors='replace') as fh:
    for line in fh:
        total += 1
        r = parse_line(line)
        if r:
            valid += 1
            vehicles_by_date[r['date_key']].add(r['vehicle_id'])

print(f"  Total lines : {total:,}")
print(f"  Valid       : {valid:,} ({valid/total*100:.1f}%)")
print(f"  Dates found : {sorted(vehicles_by_date.keys())}")
for dk in sorted(vehicles_by_date):
    print(f"    {dk}: {len(vehicles_by_date[dk]):,} unique vehicles")

print("\nDiagnosis complete.")
