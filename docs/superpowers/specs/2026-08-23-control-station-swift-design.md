# ControlStationSwift — native Apple-platform ground control app

## Goal

Replace/complement `TestScripts/webui` with a standalone, native SwiftUI app
providing the same telemetry + control experience (link status, arm/disarm,
IR-beacon body-frame view, state grid, parameter editing, log download,
message feed) on iPhone, iPad, and Mac — no browser, no Python server in the
middle. The app is itself the MAVLink client.

## Context

`TestScripts/webui/server.py` + `mav_link.py` today provide this experience
over HTTP/SSE to any browser, talking MAVLink 2 to the vehicle over UDP
(passive `udpin:0.0.0.0:14551`, matching a MAVProxy `--out` stream — see
`TestScripts/WEBUI_CONTRACT.md` for the full STATE schema and protocol
details). This project ports that experience to a native app rather than
a browser tab.

## Feasibility findings (why not MAVSDK, why not stock mavgen)

Investigated before committing to an approach; MAVSDK was evaluated twice
(once up front, once after the `mavgen_swift` limitation below was found) —
both times it lost:

- **MAVSDK-Swift** (official, gRPC client wrapping an embedded `mavsdk_server`
  C++ binary): `Package.swift` does declare `macOS(.v10_15)` support for the
  Swift client code, but the only prebuilt server binary it ships,
  `mavsdk_server.xcframework`, has no macOS slice — confirmed by
  [mavlink/MAVSDK-Swift#190](https://github.com/mavlink/MAVSDK-Swift/issues/190)
  ("no library for this platform was found"). Running on Mac would mean
  cross-compiling the C++ MAVSDK core + gRPC C++ from source — a separate,
  non-Swift build project. The repo is also dormant (last commit/release
  October 2023, pinned to old `grpc-swift`/`RxSwift`, `swift-tools-version`
  5.4), and its custom/raw-message story is unproven for our needs: an open,
  unanswered issue asks about listening to a raw `NAMED_VALUE_INT`-class
  message (same category as our `DEBUG_FLOAT_ARRAY` IRCAM need), and another
  open issue reports `setParamInt` not working at all — directly relevant
  since several `DF_*` params are integer-typed.
- **Flutter + `dart_mavlink`**: not published on pub.dev (git-submodule only),
  thinly maintained. Since the target is iPhone/iPad/Mac only, Flutter's main
  advantage (cross-OS beyond Apple) doesn't apply, while its MAVLink story is
  no more mature than the Swift option.
- **Pure-Swift MAVLink codec via `mavgen_swift.py`** (MAVLink's official code
  generator, in the ArduPilot/pymavlink tree): generates a Swift struct per
  message (field offsets, `pack()`/`init(data:)`) from the standard
  `common.xml` dialect — the same dialect `mav_link.py` uses today, so
  `DEBUG_FLOAT_ARRAY` (id 350, carrying IRCAM) needs no custom dialect XML.
  **However, the generator's shared runtime (`Packet`/parser/`Message`
  protocol) is MAVLink v1-only**: message IDs are typed `UInt8` (max 255) and
  framing uses the v1 `0xFE` start byte with no v2 header. Confirmed by
  compiling the full generated output: `error: integer literal '375'
  overflows when stored into 'UInt8'` — `DEBUG_FLOAT_ARRAY` (350) cannot be
  represented at all. This is the same "MAVLINK20 must be set before import"
  constraint `mav_link.py` documents for `pymavlink`, just baked into this
  generator's runtime instead of being an env var.

**Decision:** use `mavgen_swift.py` for the per-message struct
files only (field packing is version-agnostic and otherwise correct), and
replace/extend around its limitations by hand:

1. Generate the full output once, but vendor only the ~20 message structs
   this project actually needs (the same set `mav_link.py` handles today —
   see the Data Flow section), not all 205.
2. Mechanically patch each vendored file's `id = UInt8(N)` → `id = UInt32(N)`.
3. Hand-write the actual MAVLink 2 wire framer (`Packet`/parser/`Checksum`) —
   `0xFD` magic, 24-bit little-endian message ID, X.25 CRC-16 with
   per-message `CRC_EXTRA` — replacing the generator's v1-only runtime. This
   is the well-documented MAVLink 2 serialization format
   (mavlink.io/en/guide/serialization.html), the same format `pymavlink`
   already implements for `mav_link.py`.
4. Hand-write small `messageIdToClass`/`crcExtra` lookup tables (`UInt32`
   keyed) for just the curated message set, instead of using the generator's
   205-entry (and now known-broken) versions.

No embedded server, no gRPC, no plugin-surface gaps, full control over
parsing — more hand-written code than "just run mavgen," but well-scoped:
the same shape of work as porting `mav_link.py`, with the tedious per-message
byte-offset boilerplate still generated instead of hand-typed.

## Architecture

Three layers, mirroring the webui's own split (`mav_link.py` owns the
protocol, `server.py`/`app.js` own presentation):

1. **`MAVLinkCodec`** (Swift package, no UI/network dependencies) — the wire
   format only: hand-written MAVLink v2 framing + CRC (`mavgen_swift.py`'s
   runtime is v1-only, see Feasibility findings), plus a curated set of
   message structs generated by `mavgen_swift.py` from `common.xml` and
   patched to `UInt32` message IDs. Pure, unit-testable logic.
2. **`DroneLink`** (Swift package, depends on `MAVLinkCodec` + Apple's
   `Network.framework`) — a direct port of `mav_link.py`'s responsibilities.
   Owns the UDP listener, sends the GCS heartbeat and periodic stream-rate
   requests, decodes incoming messages into a `DroneState` struct (same shape
   as the STATE JSON schema in `WEBUI_CONTRACT.md`), and exposes
   `arm()`/`disarm()`/`setParam()`/`requestParams()`/log-download methods.
   Publishes state at ~10 Hz via `AsyncStream`/`@Observable`. One owner
   (an actor) for the connection; everyone else reads a snapshot — same rule
   as the Python version's "one receive thread" design.
3. **App target** (SwiftUI, multiplatform: iOS/iPadOS/macOS) — six panels
   matching the webui, driven by a view model wrapping `DroneLink`.

Layers 1–2 have no platform UI code, so they're unit-testable on macOS
without a simulator, and reused as-is across all three app targets.

The Xcode project is generated via `xcodegen` from a checked-in
`project.yml` (not yet installed on this machine — `brew install xcodegen`
is a setup step). Local Apple-ID signing only, no App Store distribution,
so no App Sandbox restrictions to fight — matches the webui's "trusted
network, no auth" posture.

## Data flow & protocol behavior

`DroneLink` replicates `mav_link.py`'s specific behaviors, not just the
general shape:

- **Connection**: `NWListener` bound to UDP 14551 (`udpin:0.0.0.0:14551`
  equivalent), passive side — matches the existing MAVProxy `--out` setup
  exactly; nothing changes on the vehicle/companion-computer side.
- **Liveness**: `armed`/`connected` derived from `HEARTBEAT` age, never from
  what was last commanded. Link considered down after `LINK_TIMEOUT` (3 s);
  full reopen after `SILENCE_REOPEN` (6 s) of total silence, with the same
  backoff schedule (0.5/1/2/3/5 s) as `mav_link.py`.
- **Streams**: request `ATTITUDE`(20 Hz), `LOCAL_POSITION_NED`(20 Hz),
  `DISTANCE_SENSOR`(10 Hz), `DEBUG_FLOAT_ARRAY`(30 Hz),
  `SYS_STATUS`/`BATTERY_STATUS`/`ESTIMATOR_STATUS`(2 Hz), `VFR_HUD`(5 Hz) via
  `MAV_CMD_SET_MESSAGE_INTERVAL`, re-sent every 5 s; GCS heartbeat every 1 s.
- **Arm/disarm**: `MAV_CMD_COMPONENT_ARM_DISARM` via `COMMAND_LONG`, single
  tap, no confirmation dialog — the control reflects real HEARTBEAT state,
  never the requested one.
- **Params**: `PARAM_REQUEST_LIST`/`PARAM_VALUE`/`PARAM_SET`, including the
  int-as-float bit-pattern trick from `mav_link.py` (PX4 memcpy's int32 bits
  into the float wire field) — same type table, ported directly. Writes
  refused client-side while armed unless forced.
- **Logs**: `LOG_REQUEST_LIST`/`LOG_ENTRY`/`LOG_REQUEST_DATA`/`LOG_DATA`,
  chunked with gap re-request and timeout, saved as `.ulg` into the app's
  Documents directory (Files app on iOS, Finder on Mac).
- **JSON-safety equivalent**: `DroneState` fields are `Double?`, decoded to
  `nil` for non-finite floats — same purpose as `json_safe()`, using Swift's
  native optionality.

## UI & platform adaptation

Same six panels as the webui, same order, one shared SwiftUI view hierarchy:

1. **Link + arm bar** — connection state, mode, packet rate, ARM/DISARM,
   last ack result. **Persistent chrome, not a panel**: pinned outside the
   scrolling/paneled content on every layout and every platform, never
   nested inside a scroll view, tab, or a column that might not be visible.
   Always exactly one tap away, on every device. Greyed + inert when
   `arm_state_age > 3 s`.
2. **Body-frame view** — `Canvas`, top-down, beacon dot from
   `ir.offset_fwd/right`, dashed FOV rectangle scaled by height AGL, velocity
   arrow, trail. Greyed beacon when `ir.age > 1 s`.
3. **State grid** — attitude/body-velocity/NED-position/height/battery,
   per-field greying via `age`.
4. **Params** — filter box, edit-and-set, quick buttons for `DF_SWAY_EN`,
   `DF_TGT_HOLD_EN`, `DF_YAW_HOLD_EN`, `DF_IRC_ROT`.
5. **Logs** — vehicle log list, per-row download with progress + cancel,
   downloaded-files list.
6. **Messages** — `STATUSTEXT` feed, severity-colored.

**Layout adaptation**: SwiftUI horizontal size class drives the split —
compact width (iPhone, iPad split-view) stacks panels vertically like the
current mobile-first webui; regular width (iPad full-screen, Mac) arranges
them in a two-column dashboard (body-frame + state grid left, params/logs/
messages right). One shared set of panel views, two container layouts
switching on size class — no platform-specific panel code beyond that. The
arm bar sits outside both container layouts in both cases.

**Degraded state**: matching `degraded_state()` — with no link, panels
render fully populated with nils/greyed placeholders and "NO LINK" mode
text, rather than disappearing or crashing.

## Error handling & resilience

- **Socket errors**: caught and surfaced as a link error string (mirrors
  `link_error` in the Python `Context`), never a crash; UI shows "NO LINK"
  rather than a stale/frozen display.
- **Malformed/partial MAVLink frames**: codec resyncs on the next valid
  start byte rather than throwing, same tolerance as pymavlink's parser.
- **Backgrounding (iOS/iPadOS)**: the UDP listener pauses when the app is
  backgrounded — this isn't a background service. On foreground, it reopens
  using the same reconnect logic as a fresh silence timeout. This is a real
  behavioral difference from the always-on Python server; accepted, not a
  bug, and should be called out in-app (e.g. "reconnecting" state) same as
  the webui does for a dropped SSE stream.
- **Log download failures**: timeout + gap re-request bounded (same retry
  ceiling as `log_download.py`), surfaced via an `error` field rather than
  hanging forever.
- **Param write while armed**: rejected client-side before a `PARAM_SET` is
  ever sent, matching the server's 409 behavior, with the same "disarm
  first, or force" message shown in-app.

## Testing strategy

- **MAVLinkCodec**: unit tests (Swift Testing) — encode/decode round-trips
  for every message type used, CRC validation, int-param bit-pattern
  encoding against known PX4 byte sequences, malformed-frame resync.
- **DroneLink**: unit tests against a loopback `NWListener`/`NWConnection`
  pair feeding synthetic MAVLink bytes — heartbeat timing, stream re-request
  cadence, arm/disarm command construction, reconnect/backoff timing, log
  chunk retry logic. No real vehicle needed for this layer.
- **App/UI**: manual on-device testing against the real vehicle — golden
  path (connect, arm, fly, disarm, download log) plus edge cases (stream
  drop, stale-telemetry greying, param write while armed).

## Project layout

```
ControlStationSwift/
  project.yml                 # xcodegen spec
  Packages/
    MAVLinkCodec/              # generated + hand-maintained codec, SPM package
      Sources/MAVLinkCodec/
      Tests/MAVLinkCodecTests/
    DroneLink/                 # connection, state, commands, log download
      Sources/DroneLink/
      Tests/DroneLinkTests/
  App/
    ControlStationApp.swift
    Views/
      ArmBar.swift
      BodyFrameView.swift
      StateGridView.swift
      ParamsView.swift
      LogsView.swift
      MessagesView.swift
      DashboardLayout.swift     # compact/regular switch
    ViewModels/
      DroneViewModel.swift
    Resources/
```

## Out of scope (this iteration)

- Background telemetry / push notifications while the app isn't foregrounded.
- App Store distribution, sandboxing, or notarization workflow.
- Serial/USB or `udpout`/`tcp` connection modes (webui's `--connect` flag
  supports these; this app targets the single `udpin:0.0.0.0:14551` listen
  case used today).
- Android or other non-Apple platforms.
