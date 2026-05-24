# GPS2SUMO — GPS Probe to SUMO Flow Converter

A high-performance Python tool to convert GPS probe data (NMEA GPRMC format) into flow and route files for the **SUMO (Simulation of Urban MObility)** simulator.

## Features

- **GPRMC Parsing**: Converts NMEA $GPRMC strings into structured GPS trajectories.
- **Fast Map-Matching**: Uses KD-Tree spatial indexing for high-speed matching against large SUMO networks (tested with millions of rows).
- **Heading-Aware Matching**: Scores candidate edges based on both distance and heading similarity to improve accuracy.
- **Date Splitting**: Automatically splits trajectories into separate output files by date (DDMMYY), with depart times anchored to 00:00:00 Thailand Time (UTC+7).
- **Multi-file Support**: Supports multiple input files and glob patterns (e.g., `udp.log.*`).
- **Disk Caching**: Caches the spatial index of the network (`edge_index.pkl`) to speed up subsequent runs.

## Prerequisites

- **Python 3.8+**
- **SUMO**: Must be installed on your system.
- **SUMO_HOME**: Environment variable must be set to the SUMO installation directory.
  - *Example (Windows):* `C:\Program Files (x86)\Eclipse\Sumo`

## Installation

1. Install the required Python dependencies:
   ```bash
   pip install -r requirements.txt
   ```

## Usage

### Basic Command

```bash
python gps2sumo.py --input gps-probe.txt --net osm.net.xml
```

### Multi-file & Glob Pattern

```bash
python gps2sumo.py --input "udp.log.*" --net Victorymonument.osm.net.xml --output victory-output
```

### Options

| Argument | Default | Description |
|---|---|---|
| `--input` | `gps-probe.txt` | Input file(s) or glob patterns. |
| `--net` | `osm.net.xml` | Path to the SUMO network file. |
| `--output` | `output` | Directory to save generated XML files. |
| `--radius` | `50.0` | Maximum matching radius in meters. |
| `--min-pts` | `2` | Min GPS points per vehicle per day to include. |
| `--vtype` | `car` | Vehicle type name in output XML. |
| `--skip-zero` | | Deselect GPS records with speed = 0 km/h. |
| `--no-cache` | | Rebuild KD-Tree index even if cache exists. |

## Data Format

### Timezone (Thailand Time)
The tool anchors the **depart time** to **00:00:00 Thailand Time (UTC+7)**.
- If a GPS record is `17:00:00 UTC`, it is treated as `00:00:00 ICT` (next day) and assigned a depart time of `0.0`.
- All generated `depart` values in the XML are seconds since the start of the Thailand local day.

### Traffic Direction (Left-hand Drive)
To ensure vehicles drive on the left (as in Thailand), your SUMO network (`.net.xml`) must be built with the left-hand flag.
- **Tip**: When using `netconvert`, include the `--left-hand` option.

### Input File Format

The tool expects the input file to contain GPS log lines where each line represents a single GPS probe. The format is a combination of a vehicle identifier prefix and a standard NMEA `$GPRMC` (Recommended Minimum Navigation Information) sentence:

```text
imei=<VEHICLE_ID>&rmc=$GPRMC,HHMMSS.sss,Status,Lat,N_S,Lon,E_W,Speed,Heading,Date,MV,MV_E_W,Mode*Checksum
```

Example of a valid input line:
```text
imei=352518000000000&rmc=$GPRMC,170005.00,A,1344.2014,N,10030.1205,E,25.4,180.5,050526,,,A*45
```

#### Field Descriptions

| Field | Name | Description & Format | Examples / Notes |
| :--- | :--- | :--- | :--- |
| **Prefix** | `imei` | **Vehicle ID / Device Identifier**. Spaces are automatically stripped because SUMO IDs cannot contain spaces. | `imei=352518000000000` or `imei=CAR_01` |
| **1** | `rmc` | **NMEA GPRMC Header** (prefixed with `&rmc=$GPRMC`). | `&rmc=$GPRMC` |
| **2** | `HHMMSS.sss` | **UTC Time**. Time of the GPS fix in Hours, Minutes, and Seconds (UTC timezone). | `170005.00` (17:00:05 UTC / 00:00:05 Next Day ICT) |
| **3** | `Status` | **GPS Fix Status**. Only lines with status `A` are processed. <br>- `A` = Active (Valid Fix)<br>- `V` = Void (Invalid / No Fix, Skipped) | `A` (Accepted) or `V` (Skipped) |
| **4** | `Lat` | **Latitude** in `DDMM.MMMMM` format (Degrees and Decimal Minutes). | `1344.2014` $\rightarrow$ 13° 44.2014' $\rightarrow$ 13.73669° N |
| **5** | `N_S` | **Latitude Hemisphere / Direction**. | `N` (North) or `S` (South) |
| **6** | `Lon` | **Longitude** in `DDDMM.MMMMM` format (Degrees and Decimal Minutes). | `10030.1205` $\rightarrow$ 100° 30.1205' $\rightarrow$ 100.502008° E |
| **7** | `E_W` | **Longitude Hemisphere / Direction**. | `E` (East) or `W` (West) |
| **8** | `Speed` | **Speed Over Ground** in **Knots**. The tool automatically converts this to km/h (speed × 1.852) and m/s (for SUMO). | `25.4` knots ($\approx$ 47.04 km/h) |
| **9** | `Heading` | **Track Angle / Heading** in **Degrees** (0.0 to 360.0 clockwise from true North). | `180.5` (Heading South) |
| **10** | `Date` | **Date of Fix** in `DDMMYY` format. | `050526` (5 May 2026) |
| **11-13** | (Others) | Extra GPRMC fields such as Magnetic Variation and Checksum. | Typically ignored by parser regex. |

---

### รายละเอียดรูปแบบไฟล์ข้อมูลนำเข้า (ภาษาไทย)

ไฟล์นำเข้า (Input File) จะต้องเป็นไฟล์ข้อความ (Text file) ที่บันทึกข้อมูลตำแหน่ง GPS เป็นรายบรรทัด โดยมีโครงสร้างที่ประกอบด้วยรหัสประจำตัวรถ (Vehicle ID/IMEI) และข้อมูล GPS ตามมาตรฐาน NMEA แบบ `$GPRMC` ดังนี้:

```text
imei=<VEHICLE_ID>&rmc=$GPRMC,HHMMSS.sss,Status,Lat,N_S,Lon,E_W,Speed,Heading,Date,MV,MV_E_W,Mode*Checksum
```

ตัวอย่างข้อมูลที่ถูกต้อง:
```text
imei=352518000000000&rmc=$GPRMC,170005.00,A,1344.2014,N,10030.1205,E,25.4,180.5,050526,,,A*45
```

#### ความหมายของแต่ละฟิลด์ (Field Descriptions)

| ลำดับ / ชื่อฟิลด์ | คำอธิบายและความหมาย | ตัวอย่าง / รูปแบบ |
| :--- | :--- | :--- |
| **`imei`** | **รหัสประจำตัวรถ / อุปกรณ์ GPS (Vehicle ID)**. ระบบจะตัดช่องว่าง (Space) ออกทั้งหมดโดยอัตโนมัติ เพื่อป้องกันปัญหาโครงสร้างข้อมูลของ SUMO | `imei=352518000000000` |
| **`rmc`** | **โปรโตคอลนำหน้าข้อความ NMEA `$GPRMC`** (คั่นด้วยตัวเชื่อม `&rmc=`) | `&rmc=$GPRMC` |
| **`HHMMSS.sss`** | **เวลาสากล (UTC Time)** ในรูปแบบ ชั่วโมงนาทีวินาที (ชั่วโมงนาทีวินาที.วินาทีย่อย) ใช้สำหรับคำนวณเวลารถวิ่งในจำลองจราจร | `170005.00` (เท่ากับ 17:00:05 UTC หรือ 00:00:05 น. ของวันถัดไปในเวลาไทย ICT) |
| **`Status`** | **สถานะของสัญญาณ GPS**. ระบบจะรับเฉพาะสถานะ `A` เท่านั้น:<br>- `A` = Active (สัญญาณถูกต้อง มีความแม่นยำ)<br>- `V` = Void (ไม่มีสัญญาณ/พิกัดไม่ถูกต้อง จะถูกข้ามไป) | `A` (นำไปประมวลผล) หรือ `V` (ไม่นำไปประมวลผล) |
| **`Lat`** | **พิกัดละติจูด (Latitude)** ในรูปแบบองศาและลิปดาทศนิยม (`DDMM.MMMMM`) | `1344.2014` (แปลงเป็นทศนิยมได้ `13 + (44.2014 / 60) = 13.73669°`) |
| **`N_S`** | **ทิศทางของละติจูด**. | `N` (เหนือ) หรือ `S` (ใต้) |
| **`Lon`** | **พิกัดลองจิจูด (Longitude)** ในรูปแบบองศาและลิปดาทศนิยม (`DDDMM.MMMMM`) | `10030.1205` (แปลงเป็นทศนิยมได้ `100 + (30.1205 / 60) = 100.502008°`) |
| **`E_W`** | **ทิศทางของลองจิจูด**. | `E` (ตะวันออก) หรือ `W` (ตะวันตก) |
| **`Speed`** | **ความเร็วของรถ (Speed)** มีหน่วยเป็น **Knots (น็อต)**. โปรแกรมจะทำการแปลงหน่วยเป็นกิโลเมตรต่อชั่วโมง (km/h) และเมตรต่อวินาที (m/s) โดยอัตโนมัติ | `25.4` (ประมาณ 47.04 km/h) |
| **`Heading`** | **มุมทิศทางการเคลื่อนที่ (Heading)** มีหน่วยเป็น **องศา** (0.0 ถึง 360.0 องศา ตามเข็มนาฬิกา โดยเริ่มนับ 0 จากทิศเหนือ) | `180.5` (หันหน้าไปทางทิศใต้) |
| **`Date`** | **วันที่ของข้อมูล (Date)** ในรูปแบบ วันเดือนปี ค.ศ. (สองหลักสุดท้าย) `DDMMYY` | `050526` (วันที่ 5 พฤษภาคม ค.ศ. 2026) |


### Output
For each date found in the logs, the tool generates:
- `output_DDMMYY.rou.xml`: Full route definitions.
- `output_DDMMYY.trips.xml`: Origin-Destination trips for `duarouter`.

## Performance
Using KD-Tree spatial indexing, the tool can process millions of GPS probe points in minutes. The network index is built once and cached for maximum efficiency on repeated runs.

## License
[MIT License](LICENSE)
