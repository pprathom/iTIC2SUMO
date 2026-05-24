"""
gps_parser.py
─────────────
Parse GPS probe lines in NMEA GPRMC format.

Input line format:
    imei=<ID>&rmc=$GPRMC,HHMMSS.sss,A,DDMM.MMMMM,N,DDDMM.MMMMM,E,speed,heading,DDMMYY,,,A***,AUTO

Coordinate conversion:
    DDMM.MMMMM → decimal degrees:  DD + (MM.MMMMM / 60)
    e.g. 1317.31048 → 13 + 17.31048/60 = 13.28851°

Speed conversion:
    knots × 1.852 = km/h
    km/h ÷ 3.6   = m/s  (SUMO uses m/s)
"""

from __future__ import annotations

import re
from datetime import datetime, timezone
from typing import Optional


# ── Constants ──────────────────────────────────────────────────────────────
KNOTS_TO_KMH = 1.852
KMH_TO_MS    = 1.0 / 3.6

# Pre-compiled pattern: capture imei and all core GPRMC fields
_LINE_RE = re.compile(
    r'imei=([^&]+)'
    r'&rmc=\$GPRMC,'
    r'(\d{6})(?:\.\d+)?,'   # HHMMSS[.sss]
    r'([AV]),'              # status
    r'(\d+\.\d+),'          # latitude
    r'([NS]),'              # N/S
    r'(\d+\.\d+),'          # longitude
    r'([EW]),'              # E/W
    r'([^,]*),'             # speed (knots) — may be empty
    r'([^,]*),'             # heading (degrees) — may be empty
    r'(\d{6})'              # DDMMYY date
)


# ── Coordinate helpers ──────────────────────────────────────────────────────

def ddmm_to_decimal(ddmm: str, direction: str) -> float:
    """
    Convert NMEA DDMM.MMMMM string to decimal degrees.

    Examples
    --------
    ddmm_to_decimal('1317.31048', 'N') → 13.28851
    ddmm_to_decimal('10054.89226', 'E') → 100.91487
    """
    value = float(ddmm)
    degrees = int(value / 100)
    minutes = value - degrees * 100
    decimal = degrees + minutes / 60.0
    if direction in ('S', 'W'):
        decimal = -decimal
    return decimal


def _parse_time_date(time_str: str, date_str: str) -> Optional[datetime]:
    """
    Build a UTC datetime from GPRMC time (HHMMSS) and date (DDMMYY) strings.
    Returns None if the date is clearly invalid (e.g. GPS epoch-zero bug).
    """
    h  = int(time_str[0:2])
    mn = int(time_str[2:4])
    s  = int(time_str[4:6])
    dd = int(date_str[0:2])
    mm = int(date_str[2:4])
    yy = int(date_str[4:6])
    yyyy = 2000 + yy
    # Reject clearly invalid dates (GPS epoch-zero bug -> year 2070 or 1970)
    if yyyy < 2000 or yyyy > 2099:
        return None
    try:
        return datetime(yyyy, mm, dd, h, mn, s, tzinfo=timezone.utc)
    except ValueError:
        return None


# ── Public API ──────────────────────────────────────────────────────────────

def parse_line(line: str) -> Optional[dict]:
    """
    Parse a single GPS probe line.

    Returns a dict with keys:
        vehicle_id  str       IMEI identifier
        timestamp   datetime  UTC datetime
        date_key    str       'DDMMYY' string (used for output file grouping)
        lat         float     Latitude  in decimal degrees
        lon         float     Longitude in decimal degrees
        speed_kmh   float     Speed in km/h
        speed_ms    float     Speed in m/s  (for SUMO departSpeed)
        heading     float     Heading in degrees (0–360, clockwise from north)

    Returns None if the line is invalid, has no fix (V), or cannot be parsed.
    """
    line = line.strip()
    if not line:
        return None

    m = _LINE_RE.search(line)
    if not m:
        return None

    (vehicle_id, time_str, status,
     lat_str, ns, lon_str, ew,
     speed_str, heading_str, date_str) = m.groups()

    # Clean vehicle ID: remove ALL spaces as SUMO IDs cannot have them
    vehicle_id = vehicle_id.replace(' ', '')

    # Only process valid fixes
    if status != 'A':
        return None

    try:
        lat = ddmm_to_decimal(lat_str, ns)
        lon = ddmm_to_decimal(lon_str, ew)

        speed_knots = float(speed_str) if speed_str.strip() else 0.0
        speed_kmh   = speed_knots * KNOTS_TO_KMH
        speed_ms    = speed_kmh   * KMH_TO_MS

        heading = float(heading_str) if heading_str.strip() else 0.0

        timestamp = _parse_time_date(time_str, date_str)
        if timestamp is None:
            return None  # invalid/epoch-zero date from GPS firmware bug

        # --- Timezone Adjustment for Grouping ---
        # Use Thailand Date (ICT = UTC+7) for the date_key (file naming)
        from datetime import timedelta
        ict_time = timestamp + timedelta(hours=7)
        ict_date_str = ict_time.strftime('%d%m%y')

    except (ValueError, OverflowError):
        return None

    return {
        'vehicle_id': vehicle_id,
        'timestamp':  timestamp,
        'date_key':   ict_date_str,
        'lat':        lat,
        'lon':        lon,
        'speed_kmh':  speed_kmh,
        'speed_ms':   max(0.0, speed_ms),
        'heading':    heading % 360,
    }


def parse_file(filepath: str, show_progress: bool = True) -> list[dict]:
    """
    Read and parse an entire GPS probe file.

    Returns a list of valid parsed records (dicts).
    Invalid / no-fix lines are silently skipped; a summary is printed.
    """
    try:
        from tqdm import tqdm
        _tqdm_available = True
    except ImportError:
        _tqdm_available = False

    records      = []
    total_lines  = 0
    skipped      = 0

    opener = open(filepath, 'r', encoding='utf-8', errors='replace')

    if show_progress and _tqdm_available:
        iterator = tqdm(opener, desc="Parsing GPS data", unit=" lines",
                        unit_scale=True, dynamic_ncols=True)
    else:
        iterator = opener

    with opener:
        for line in iterator:
            total_lines += 1
            record = parse_line(line)
            if record is None:
                skipped += 1
            else:
                records.append(record)

    valid = total_lines - skipped
    pct   = valid / total_lines * 100 if total_lines else 0
    print(f"  Parsed {total_lines:,} lines → {valid:,} valid ({pct:.1f}%), "
          f"{skipped:,} skipped (invalid/no-fix)")
    return records
