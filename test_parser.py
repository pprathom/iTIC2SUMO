from gps_parser import parse_line, ddmm_to_decimal

# Test coordinate conversion
lat = ddmm_to_decimal('1317.31048', 'N')
lon = ddmm_to_decimal('10054.89226', 'E')
print(f"Lat: 1317.31048,N  -> {lat:.6f} deg  (expected ~13.28851)")
print(f"Lon: 10054.89226,E -> {lon:.6f} deg  (expected ~100.91487)")

# Test speed conversion
knots = 24.4130545356496
kmh   = knots * 1.852
ms    = kmh / 3.6
print(f"Speed: {knots:.4f} kn -> {kmh:.3f} km/h -> {ms:.4f} m/s")

# Test full line parse
SAMPLE_LINES = [
    "imei=iLP0AC53623310DFC9091BDDA63DD8A8AAAE&rmc=$GPRMC,170016.000,A,1317.31048,N,10054.89226,E,24.4130545356496,2.009255,050526,,,A***,AUTO",
    "imei=iLP00537220D1D53ECD7D0250510035BB3E5&rmc=$GPRMC,170020.000,A,1316.42530,N,10055.81326,E,-0.539956803456,36.160378,050526,,,A***,AUTO",
    "imei=iLP0845367A6F765EC891DB1CB093BA30E49&rmc=$GPRMC,170028.000,A,1351.32106,N,10031.17024,E,42.852392548618,2.587478,050526,,,A***,AUTO",
    "imei=iLP0A1056409E07AA10430681F63F23B1040&rmc=$GPRMC,170042.000,A,1336.73968,N,9950.35290,E,39.3031409287458,2.080115,050526,,,A***,AUTO",
]

print()
all_ok = True
for line in SAMPLE_LINES:
    r = parse_line(line)
    if r:
        vid = r["vehicle_id"][:22]
        print(f"  OK  {vid}...  lat={r['lat']:.5f}  lon={r['lon']:.5f}  "
              f"speed={r['speed_kmh']:.2f} km/h  date={r['date_key']}  "
              f"ts={r['timestamp']}")
    else:
        print(f"  FAIL: {line[:60]}")
        all_ok = False

print()
print("Parser test:", "PASSED" if all_ok else "FAILED")

# Test depart seconds
from route_builder import _anchor_seconds
from datetime import datetime, timezone
ts = datetime(2026, 5, 5, 17, 0, 16, tzinfo=timezone.utc)
dep = _anchor_seconds(ts)
print(f"Depart seconds for 17:00:16 UTC = {dep:.0f}  (expected 61216)")
