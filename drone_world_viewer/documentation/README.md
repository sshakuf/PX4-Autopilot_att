# Drone World Viewer

Standalone local Three.js + TypeScript replay viewer. No drone connection, firmware build, or flight commands. Node/Vite serves the UI; Python/pyulog is used only to import ULogs.

## Integrated server (normal use)

Open **http://localhost:8000/world-viewer/** while `drone_server.py` is running. The Python dashboard also links to it. No Vite/Node server is required. Both ULog import and live telemetry use this same Python server; the connection field defaults to the page origin, including on a Pi or remote host.

The frontend source remains in this worktree. To rebuild and deploy changes into the Python project:

```sh
npm run deploy -- /Users/sshakuf/Development/SpinAir/DroneSpinAirCam
```

Deployment bundles the UI into `static/drone_world_viewer/` and copies the canonical ULog converter into `tools/world_viewer/import_ulog.py`. Generated example flight data is excluded. Ship those directories plus `pipeline/world_viewer_routes.py` and `pipeline/world_viewer_telemetry.py` with the Python application. Install its requirements (including pyulog); restart Python after backend changes. Frontend rebuilds need a browser refresh only.

## Standalone development (optional)

Use Node 22.12+ and Python 3 with pyulog installed:

```sh
cd /Users/sshakuf/Development/SpinAir/PX4-Autopilot_att/.worktrees/ir_cam_seek_beacon/drone_world_viewer
npm install
python3 -m pip install -r scripts/requirements.txt
npm run dev
```

Open http://localhost:5178. Click **Open flight** to select a `.ulg` or exported `.json`. In standalone development, raw ULog import requires the local dev server and Python; The integrated Python server supports both formats. `PYTHON=/path/to/python npm run dev` selects a different interpreter.

**Open local example** loads `public/example.json`, generated locally from the September 22 repaired log. Neither logs nor generated replays are tracked in git. Recreate it with:

```sh
npm run import -- /Users/sshakuf/Development/SpinAir/PX4-Autopilot_att/TestScripts/webui/downloads/log_128_fixed.ulg public/example.json
```

Export replay saves a self-contained JSON dataset for reopening without Python. Initial parameters, parameter changes, firmware metadata and available topic fields are preserved. Large logs over 100 MB should use the CLI converter. Import errors appear in the sidebar, leaving the previously loaded flight available. Uploads are held in a temporary directory and removed after conversion.

## Controls

- Drag to orbit; scroll to zoom. Orbit / Top / Side / Follow choose a camera view. Fit flight resets the camera framing.
- Play, pause, speed selector, 0.1 s stepping, slider scrubbing and clicking the speed plot all use one timeline.
- Space toggles playback; left/right arrows step when focus is outside a form control.
- The cyan nose denotes body +X. Velocity is green, commanded velocity purple; arrow length is speed times one second.
- Yellow thick arrow starts at the exact drone center and shows `pos_control_health.thrust_total_n/e`: combined horizontal thrust command after arbitration, in NED. This is a normalized command, not measured motor force in Newtons. It is not rotated by attitude again. Default display scale is 3 scene meters per normalized unit; the sidebar slider adjusts this from 1 to 10. The arrow is drawn over the airframe for visibility. Zero thrust has no directional arrow; missing or stale health samples hide it.
- Amber ring is the recorded target estimate, not surveyed truth. A dashed line connects it to the vehicle.
- Sidebar events jump directly to position resets. Display toggles hide the trail, target or arrows.

## Geometry and integrity

PX4 body coordinates are forward/right/down. The scene maps NED `(north,east,down)` to Three.js `(east,-down,-north)`. Logged WXYZ quaternions are normalized and transformed into the scene basis; interpolation uses SLERP. Euler readouts use ZYX roll/pitch/yaw.

Position is relative to the first valid XYZ sample. Known single EKF position resets are compensated by subtracting accumulated `delta_xy` / `delta_z`. Missing deltas or skipped reset counts split the trail; those events are labeled discontinuities. Attitude interpolation does not cross a quaternion reset. Unknown reset transforms and estimator yaw realignments cannot be fully reconstructed from this viewer's simple position correction.

Linear position interpolation only spans valid samples in the same segment within 0.3 s. Status/IR use the last sample at or before the playhead, up to 0.3 s old. Older samples disappear. Missing fields remain unavailable, never fabricated as zero. IR `valid` may still include observations held by the firmware driver; camera exposure timestamps are not present.

Target position uses the logged controller offset and height, not a new camera estimator. Recorded `target_valid` plus finite offsets/positive height controls marker visibility; validity semantics depend on the source firmware. The grid is a local reference plane inferred from the current controller height. It can shift as height estimates change. It falls back to the first usable target height, or an illustrative plane if unavailable. It is not measured terrain. The drone shape is illustrative, not a measured mechanical model.

This first version does not draw a calibrated camera footprint or invent target predictions through loss. Recovery state fields, when present, are preserved in imported JSON but are not yet visualized. There is no ground-truth marker, rope model, or physics simulation.

## Architecture

- `scripts/import_ulog.py`: schema-aware ULog to version-1 replay JSON; nonfinite values become null.
- `vite.config.ts`: local binary upload endpoint invoking the converter without a shell.
- `src/replay.ts`: validation, binary-search sampling, reset handling and coordinate transformations.
- `src/main.ts`: scene, UI and shared playback clock.

Replay JSON contains `version`, `name`, `duration`, `streams` (topic names to timestamped rows), `parameters`, `parameterChanges`, `warnings`, `dropoutCount` and optional firmware `info`. Times are seconds from the log's start timestamp. Only uORB instance 0 is selected. Other topics and instances are not imported.

```sh
npm test
npm run build
```

The production build is in `dist` with base path `/world-viewer/`. Use the deploy command above to serve it through FastAPI, including ULog import. The deploy command excludes generated example flight data.

## Flights without valid position

A log with invalid XYZ position still opens in **attitude-only** mode. Tilt, heading and logged thrust command replay at an illustrative fixed origin. An on-scene notice identifies this mode. The viewer does not use invalid raw coordinates to create a path; movement trails, position-based target markers and velocity arrows are hidden. Normal spatial replay resumes when valid position samples are available. This also applies during position gaps within otherwise valid flights.

## Live MAVLink viewer

The top bar accepts the **Python server URL**, normally `http://localhost:8000` (or `http://<Pi-IP>:8000`). Click **Connect live**. The browser connects to `/ws/world_viewer`; the Python server reuses its existing MAVSDK/MAVLink aircraft connection. The viewer sends no arm, mode, RC, parameter or other vehicle commands.

The updated backend files live in `DroneSpinAirCam`: `drone_server.py` and `pipeline/world_viewer_telemetry.py`. Start/restart that backend to expose the new endpoint. If it runs on a Pi, deploy those files there first. Existing MAVLink routing and configuration remain in `DroneSpinAirCam/px4_link.json`.

Start the backend using your existing service controls, or directly:

```sh
cd /Users/sshakuf/Development/SpinAir/DroneSpinAirCam
/opt/anaconda3/bin/python3 drone_server.py
```

Live mode supports attitude, valid local position/velocity and IR score. It displays no thrust arrow or metric target marker because those custom uORB fields are not currently carried by this MAVLink stream. Live position is relative to its first valid sample; it relies on MAVSDK local-position health, and has no EKF reset-delta correction or movement trail. Invalid position uses attitude-only display. The fixed live grid is illustrative, not measured ground.

The server sends snapshots at up to 20 Hz, independent of the vision pipeline. Both ends reject samples older than one second, including cached data on an otherwise connected WebSocket. Loss of telemetry hides the model. Disconnect live returns to the previous replay (from its beginning). Failed connections require explicit disconnect/reconnect; this viewer does not restart the backend or aircraft link. A production HTTPS viewer requires a `https://`/`wss://` backend.

Validation used a local fixture with the actual WebSocket handler and snapshot function, plus unit tests; real-aircraft telemetry has not been verified in this change.

## Live relative target

Fresh IRCAM body-frame bearings plus its reported height now produce a target marker even without valid vehicle XY. The viewer rotates the bearing with attitude and intersects a horizontal plane at that height. The scene explicitly labels this as a relative target around an illustrative drone origin. This is a viewer-derived estimate, not the controller's filtered target state. It assumes the camera is at the drone center (no lever-arm correction). Missing/stale detections, invalid height or an upward/horizon ray hide the target. It does not use prediction fields as measured offsets. The first valid live target automatically frames the camera to include both drone and target; Fit flight can repeat this.
