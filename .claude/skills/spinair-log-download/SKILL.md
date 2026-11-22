---
name: spinair-log-download
description: Use when a SpinAir flight needs its onboard PX4 ulog pulled from the real vehicle over MAVLink (ELRS radio or serial) - "download the latest log", "get the log from the drone", a tlog is newer than every local ulog, or a ulog download stalls, times out, or cannot bind port 14551/14553.
---

# SpinAir log download

Pull a `.ulg` off the vehicle's SD card over the MAVLink link, without QGroundControl.

## Which endpoint

Check what already holds the radio. Only one process can own the serial port, and
`drone_server.py` and MAVSDK own UDP 14553 and 14551.

```bash
pgrep -fl "mavproxy|drone_server" ; lsof -nP -iUDP:14550 -iUDP:14551 -iUDP:14553
```

| Situation | Connection string |
|---|---|
| Vehicle on the bench, USB cable to the flight controller | `/dev/cu.usbmodem*` (PX4 USB MAVLink, any baud); or let QGC download it, it lands in `~/Documents/QGroundControl Daily/Logs/` |
| Ground stack running (MAVProxy fans out to 14550/14551/14553) | `udpin:0.0.0.0:14550` (the QGC output; free unless QGC is open) |
| Nothing running, ELRS module on USB | `/dev/cu.usbserial-*,460800` (device from `ls /dev/cu.usbserial*`) |
| Only the PX4 webui running | stop it, or use its `:8080` `/api/logs*` endpoints instead |

Prefer USB for anything over about 200 kB. Measured 2026-11-22: ELRS with the ground stack's
20 Hz MANUAL_CONTROL running gave 250 B/s, so a 1.2 MB log is over an hour and a 5 MB flight
log is unusable. Over the radio, stop the stick stream (lower `manual_control_hz` in
`px4_link.json`, or stop `drone_server.py`) before starting.

Close QGroundControl first when using 14550: it sits on that port and its own parameter download
floods the radio. Rename an abandoned partial download to `.part` so the "latest by mtime" lookup
in spinair-debug does not pick it up.

## Download

Use the windowed downloader in the ground repo. It requests 20 chunks of 90 B at a time,
re-requests only the missing tail of a window, and appends completed windows so a killed run
resumes. Save into the webui downloads folder so the debug skill's "latest by mtime" lookup sees it.

```bash
cd /Users/sshakuf/Development/SpinAir/DroneSpinAirCam
/opt/anaconda3/bin/python3 tools/download_ulog.py --connection udpin:0.0.0.0:14550 --list
#   id   0  2026-11-22 11:11:22  1.20 MB        <- one line per log; "no time" when GPS-denied
/opt/anaconda3/bin/python3 tools/download_ulog.py --connection udpin:0.0.0.0:14550 --id 0 \
    --out /Users/sshakuf/Development/SpinAir/PX4-Autopilot_att/TestScripts/webui/downloads/log_0_2026-11-22-11-11-22.ulg
```

"Latest" is the highest id in the list (ids are the card's file order), not the newest
`time_utc`. `--id` omitted means highest id. `--window 10` if the link is very lossy.

Run the download in the background with a 10 minute timeout and report its progress lines
(`xx%  bytes  B/s  s left`). Over ELRS expect a few kB/s: a 1 MB log is minutes, a 5 MB flight
log can be 20 minutes or more. If the timeout kills it, run the same command again: an existing
`--out` file is resumed on a 90 B boundary, nothing is re-sent. Delete the file to start over.

## Checks before trusting "latest"

1. The vehicle's list is the truth. Compare its ids and times with the local files; the
   webui names are `log_<id>_<utc>.ulg`, QGC names `log_<n>_<date>.ulg`.
2. `time_utc` is only meaningful if the vehicle had a clock; GPS-denied boots show `2000-01-01`.
3. STATUSTEXT in `logs/mav.tlog` names each armed session's file (`/fs/microsd/log/sessNNN/logNNN.ulg`).
   If those sessions are missing from the list, the card was erased or swapped, say so.
4. Open the file. `KeyError: 'estimator_status_flags'` means the logger wrote data for a topic
   whose format it dropped ("Format ... too long"); repair and reopen:

```python
import io, sys
sys.path.insert(0, '/Users/sshakuf/Development/SpinAir/DroneSpinAirCam/tools/navigation_estimator')
from beacon_nav.ulog_adapter import repair_ulog_bytes   # (path) -> (bytes, dropped_count)
from pyulog import ULog
path = '<file>.ulg'
try:
    u = ULog(path)
except KeyError:
    data, dropped = repair_ulog_bytes(path)
    open(path.replace('.ulg', '_fixed.ulg'), 'wb').write(data)   # keep the original
    u = ULog(io.BytesIO(data))                                  # or ULog(path, message_name_filter_list=[...])
```

## Common mistakes

| Mistake | Fix |
|---|---|
| `TestScripts/webui/log_download.py --download` over the radio: stalls after ~700 B, "timed out after 12 retries" | It requests the whole file at once; radio flow control throttles LOG_DATA to zero. Use `tools/download_ulog.py`. |
| Binding `udpin:0.0.0.0:14551` or `14553` | Owned by MAVSDK / drone_server. Use 14550. |
| Reading the vehicle list with pymavlink's default MAVLink 1 | Set `MAVLINK20=1` (the tool does). |
| Two MAVLink clients on 14550 at once (list + download) | One at a time; the list is printed by the download run anyway. |
| Assuming the vehicle is on | Probe for a sys 1 HEARTBEAT first; the tool exits "no heartbeat" after 15 s. |
