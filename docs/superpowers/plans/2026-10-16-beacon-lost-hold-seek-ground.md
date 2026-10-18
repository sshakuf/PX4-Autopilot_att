# Beacon Lost: Hold / Predict / Seek (Ground Station) Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** The ground mission software reads PX4's hold/recovery state from the beacon debug array, keeps control with PX4 while it is recovering instead of handing back on its own timer, and tells the operator to stop the mothership and raise the SpinAir.

**Architecture:** Three pure Python layers already exist and stay pure: `mission_telemetry` parses the MAVLink array into evidence, `MissionManager.evaluate` decides owner and phase from evidence, `operator_guidance` maps the status to an operator stage. Each gains the hold-state fields; no new transport code. The PX4 side of the contract is Task 10 of the PX4 plan.

**Tech Stack:** Python 3, pytest (`python3 -m pytest -q -p no:cacheprovider <files>`), FastAPI server unchanged.

**Spec:** `/Users/sshakuf/Development/SpinAir/PX4-Autopilot_att/.worktrees/ir_cam_seek_beacon/docs/superpowers/specs/2026-10-16-beacon-lost-hold-seek-design.md`, section 6.

## Global Constraints

- Repo: `/Users/sshakuf/Development/SpinAir/DroneSpinAirCam`. Use full paths; do not `cd`. Check `git status` first and work on a branch named `beacon-lost-recovery` created from the current branch.
- Run tests by naming files explicitly, never `pytest tests` (DEBUG.md rule).
- Wire contract from PX4 (`DEBUG_FLOAT_ARRAY`, name `IRCAM`): `array_id 0` = `data[0..6]` beacon only (unchanged); `array_id 1` adds `data[7] state, data[8] pred_n, data[9] pred_e, data[10] t_state, data[11] loss_kind, data[12] height`. State values: `0 idle, 1 track, 2 coast, 3 predict, 4 seek, 5 lost`. Loss kind: `0 none, 1 dropout, 2 edge`.
- Older firmware (array_id 0 only) must keep today's behaviour byte-for-byte: `hold_state None`, 3 s gap timer handback.
- Commit after every task, messages ending with `Co-Authored-By: Claude Fable 5.1 <noreply@anthropic.com>`.
- Not in this plan: rendering the hold state in the Next.js tactical UI (spec 6.4). The beacon readout component could not be located by grepping for `offset_fwd`/`spot_score` under the UI sources; the mission status JSON produced by Task 3 carries `beacon.hold_state` and `beacon.pred_m` so the UI change is a follow-up with that contract.

## Review Focus

1. **Layout 1 with garbage in data[7..12].** A NaN or out-of-range state must not crash the parser or be taken as "recovering"; it must fall back to `hold_state None`. Test in Task 1.
2. **PX4 reports LOST while the ground's gap timer is still running.** The ground must hand back immediately, not 3 s later. Test in Task 3.
3. **Recovery longer than the gap timer.** PREDICT plus SEEK can last 9 s at 0.5 m; the owner must stay `px4_beacon` the whole time without any valid beacon frame. Test in Task 3.
4. **Stale array during recovery.** If the link drops for more than `beacon_gap_tolerance_s` while PX4 reported SEEK, hand back as today (stale evidence is unknown, not recovering). Test in Task 3.
5. **COAST must not flash the warning.** The operator stage shows recovery only for PREDICT and SEEK; 350 ms coasts stay on `px4_tracking`. Test in Task 4.

---

### Task 1: Parse the layout-1 hold-state fields

**Files:**
- Modify: `pipeline/mission_telemetry.py:12-46`
- Test: `tests/test_mission_telemetry.py`

**Interfaces:**
- Produces: `parse_beacon_fields` returns, for `array_id in (0, 1)`, the existing keys plus `hold_state` (int 0..5 or None), `pred_n_m`, `pred_e_m`, `t_state_s`, `loss_kind` (int or None), `height_m`; `hold_active` becomes `True/False` when `hold_state` is known (`state in (1, 2, 3, 4)`), else `None`; `layout` is `"IRCAM/0"` or `"IRCAM/1"`.

- [ ] **Step 1: Write the failing tests**

Append to `tests/test_mission_telemetry.py`:

```python
def test_layout_one_exposes_hold_state_and_prediction():
    data = [4, -3, 0.2, 0.1, 1, 7, 90] + [3, 0.12, -0.05, 0.8, 2, 0.21] + [0] * 45
    report = parse_beacon_message(message(array_id=1, data=data), 10)
    assert report['layout'] == 'IRCAM/1'
    assert report['valid'] is True
    assert report['hold_state'] == 3
    assert report['hold_active'] is True
    assert report['pred_n_m'] == 0.12 and report['pred_e_m'] == -0.05
    assert report['t_state_s'] == 0.8
    assert report['loss_kind'] == 2
    assert report['height_m'] == 0.21


def test_layout_one_hold_active_follows_state():
    base = [4, -3, 0.2, 0.1, 1, 7, 90]
    for state, active in ((0, False), (1, True), (2, True), (4, True), (5, False)):
        data = base + [state, 0, 0, 0, 0, 0.2] + [0] * 45
        assert parse_beacon_message(message(array_id=1, data=data), 10)['hold_active'] is active


def test_layout_one_with_bad_state_falls_back_to_unknown():
    base = [4, -3, 0.2, 0.1, 1, 7, 90]
    for bad in (float('nan'), 7, -1):
        data = base + [bad, 0, 0, 0, 0, 0.2] + [0] * 45
        report = parse_beacon_message(message(array_id=1, data=data), 10)
        assert report is not None and report['valid'] is True
        assert report['hold_state'] is None and report['hold_active'] is None


def test_layout_zero_is_unchanged():
    report = parse_beacon_message(message(), 10)
    assert report['layout'] == 'IRCAM/0'
    assert report['hold_state'] is None and report['hold_active'] is None
    assert report['pred_n_m'] is None and report['t_state_s'] is None
```

Also change the existing `test_unknown_layout_and_malformed_validity_ignored`: replace `assert parse_beacon_message(message(array_id=1), 10) is None` with `assert parse_beacon_message(message(array_id=2), 10) is None`.

- [ ] **Step 2: Run the tests to verify they fail**

Run: `python3 -m pytest -q -p no:cacheprovider /Users/sshakuf/Development/SpinAir/DroneSpinAirCam/tests/test_mission_telemetry.py`
Expected: the four new tests FAIL (`array_id=1` returns None).

- [ ] **Step 3: Implement the parser change**

Replace `parse_beacon_fields` in `pipeline/mission_telemetry.py`:

```python
HOLD_STATES = {0: "idle", 1: "track", 2: "coast", 3: "predict", 4: "seek", 5: "lost"}
HOLD_ACTIVE_STATES = (1, 2, 3, 4)
RECOVERY_STATES = (2, 3, 4)


def parse_beacon_fields(name, array_id, data, received_at):
    """Parse the IRCAM wire layouts from raw fields. Single source of truth for
    both MAVLink readers (pymavlink message and MAVSDK DEBUG_FLOAT_ARRAY JSON).

    array_id 0 (PX4 drivers/ir_cam/IrCam.cpp): data[0..6] image pixels, angles,
    validity, spot id and score. array_id 1 appends the target-hold state from
    target_hold_status: data[7] state (0 idle, 1 track, 2 coast, 3 predict,
    4 seek, 5 lost), data[8..9] predicted beacon offset NED [m], data[10] time in
    state [s], data[11] loss kind (0 none, 1 dropout, 2 edge), data[12] height [m].
    Unknown or malformed hold fields stay None; the beacon fields are still used.
    """
    if isinstance(name, bytes):
        name = name.decode("ascii", errors="replace")
    if str(name or "").rstrip("\x00") != "IRCAM" or array_id not in (0, 1):
        return None
    data = data or ()
    if len(data) < 7:
        return None
    def finite(index):
        try:
            value = float(data[index])
            return value if math.isfinite(value) else None
        except (ValueError, TypeError, OverflowError, IndexError):
            return None
    validity = finite(4)
    if validity not in (0.0, 1.0):
        return None
    if validity == 1.0 and any(finite(index) is None for index in range(4)):
        return None
    report = {
        "received_monotonic": received_at,
        "valid": validity == 1.0,
        "dx_px": finite(0), "dy_px": finite(1),
        "angle_x_rad": finite(2), "angle_y_rad": finite(3),
        "spot_id": finite(5), "spot_score": finite(6),
        "hold_active": None, "distance_m": None,
        "hold_state": None, "pred_n_m": None, "pred_e_m": None,
        "t_state_s": None, "loss_kind": None, "height_m": None,
        "layout": "IRCAM/%d" % array_id,
    }
    if array_id == 1 and len(data) >= 13:
        state = finite(7)
        if state is not None and state == int(state) and int(state) in HOLD_STATES:
            report["hold_state"] = int(state)
            report["hold_active"] = int(state) in HOLD_ACTIVE_STATES
            report["pred_n_m"] = finite(8)
            report["pred_e_m"] = finite(9)
            report["t_state_s"] = finite(10)
            kind = finite(11)
            report["loss_kind"] = int(kind) if kind is not None and kind in (0.0, 1.0, 2.0) else None
            report["height_m"] = finite(12)
    return report
```

- [ ] **Step 4: Run the tests to verify they pass**

Run: `python3 -m pytest -q -p no:cacheprovider /Users/sshakuf/Development/SpinAir/DroneSpinAirCam/tests/test_mission_telemetry.py`
Expected: all PASS.

- [ ] **Step 5: Confirm the MAVSDK path forwards array_id**

Read `drone_server.py` lines 514-590 (the `mavlink_direct` DEBUG_FLOAT_ARRAY handler). It must pass the message's `array_id` field into `parse_beacon_fields`, not a constant 0. If it passes a constant, change it to `payload.get("array_id")` (the JSON field name MAVSDK uses for `DEBUG_FLOAT_ARRAY.array_id`). No test exists for that handler; note the finding in the commit body.

- [ ] **Step 6: Commit**

```bash
git -C /Users/sshakuf/Development/SpinAir/DroneSpinAirCam add pipeline/mission_telemetry.py tests/test_mission_telemetry.py
git -C /Users/sshakuf/Development/SpinAir/DroneSpinAirCam commit -m "mission_telemetry: parse IRCAM layout 1 (PX4 target-hold state)

PX4 now appends state, predicted offset, time in state, loss kind and
height as data[7..12] with array_id 1. hold_active is derived from the
state; layout 0 and malformed hold fields keep hold_state None.

Co-Authored-By: Claude Fable 5.1 <noreply@anthropic.com>"
```

---

### Task 2: Carry the hold state through the evidence snapshot

**Files:**
- Modify: `pipeline/mission_telemetry.py:84-125` (`snapshot`)
- Test: `tests/test_mission_telemetry.py`

**Interfaces:**
- Consumes: Task 1 report keys.
- Produces: `snapshot()` returns `beacon_hold_active` (bool or None), `beacon_hold_state` (int or None), `beacon_pred_m` (`[n, e]` or None), `beacon_t_state_s` (float or None), `beacon_loss_kind` (int or None). All None when the beacon evidence is stale.

- [ ] **Step 1: Write the failing tests**

Append to `tests/test_mission_telemetry.py`:

```python
def test_snapshot_carries_hold_state_only_while_fresh():
    data = [4, -3, 0.2, 0.1, 1, 7, 90] + [4, 0.1, 0.0, 2.5, 1, 0.5] + [0] * 45
    state = SimpleNamespace(connected=True, yaw=0, attitude_received_monotonic=10,
                            mission_beacon=parse_beacon_message(message(array_id=1, data=data), 10))
    fresh = snapshot(state, 10.5)
    assert fresh['beacon_hold_state'] == 4
    assert fresh['beacon_hold_active'] is True
    assert fresh['beacon_pred_m'] == [0.1, 0.0]
    assert fresh['beacon_t_state_s'] == 2.5
    assert fresh['beacon_loss_kind'] == 1
    stale = snapshot(state, 12)
    assert stale['beacon_hold_state'] is None
    assert stale['beacon_hold_active'] is None
    assert stale['beacon_pred_m'] is None


def test_snapshot_layout_zero_keeps_unknown_hold():
    state = SimpleNamespace(connected=True, yaw=0, attitude_received_monotonic=10,
                            mission_beacon=parse_beacon_message(message(), 10))
    data = snapshot(state, 10.5)
    assert data['beacon_hold_state'] is None and data['beacon_hold_active'] is None
```

- [ ] **Step 2: Run the tests to verify they fail**

Run: `python3 -m pytest -q -p no:cacheprovider /Users/sshakuf/Development/SpinAir/DroneSpinAirCam/tests/test_mission_telemetry.py`
Expected: FAIL with `KeyError: 'beacon_hold_state'`.

- [ ] **Step 3: Implement**

In `snapshot()`, replace the `"beacon_hold_active": None,` line of the returned dict with:

```python
        "beacon_hold_active": beacon.get("hold_active") if beacon_fresh else None,
        "beacon_hold_state": beacon.get("hold_state") if beacon_fresh else None,
        "beacon_pred_m": ([beacon.get("pred_n_m"), beacon.get("pred_e_m")]
                          if beacon_fresh and beacon.get("hold_state") is not None
                          and beacon.get("pred_n_m") is not None and beacon.get("pred_e_m") is not None
                          else None),
        "beacon_t_state_s": beacon.get("t_state_s") if beacon_fresh else None,
        "beacon_loss_kind": beacon.get("loss_kind") if beacon_fresh else None,
```

- [ ] **Step 4: Run the tests to verify they pass**

Run: `python3 -m pytest -q -p no:cacheprovider /Users/sshakuf/Development/SpinAir/DroneSpinAirCam/tests/test_mission_telemetry.py`
Expected: all PASS.

- [ ] **Step 5: Commit**

```bash
git -C /Users/sshakuf/Development/SpinAir/DroneSpinAirCam add pipeline/mission_telemetry.py tests/test_mission_telemetry.py
git -C /Users/sshakuf/Development/SpinAir/DroneSpinAirCam commit -m "mission_telemetry: expose PX4 hold state in the evidence snapshot

Co-Authored-By: Claude Fable 5.1 <noreply@anthropic.com>"
```

---

### Task 3: Keep control with PX4 while it recovers; hand back on LOST

**Files:**
- Modify: `pipeline/mission_manager.py:126-150, 196-203`
- Test: `tests/test_mission_manager.py`

**Interfaces:**
- Consumes: evidence keys `beacon_hold_state`, `beacon_pred_m`, `beacon_t_state_s` from Task 2.
- Produces: `evaluate()` treats `beacon_hold_state in (2, 3, 4)` as "beacon present" (owner stays `px4_beacon`), `beacon_hold_state == 5` as an immediate handback, and reports `beacon: {status: visible|recovering|not_visible|unknown, hold_active, hold_state, pred_m, t_state_s}`.

- [ ] **Step 1: Write the failing tests**

Append to `tests/test_mission_manager.py` (reuse the file's `evidence()` and `advance()` helpers; read lines 1-18 to see their signatures):

```python
def _px4_owner(manager):
    """Acquire the beacon; advance() ticks every 0.25 s from 0 to 2.0, so the
    next evaluate must be at 2.25 (the stale-tick rule resets on gaps > 0.5 s)."""
    manager.start('pickup', 0)
    status = advance(manager, evidence(beacon_visible=True))
    assert status['owner'] == 'px4_beacon'
    return status


def test_recovery_states_keep_px4_owner_without_any_beacon_frame():
    # Review Focus 3: PREDICT + SEEK can last 9 s, well past beacon_gap_tolerance_s
    manager = MissionManager()
    _px4_owner(manager)
    t = 2.25
    for state in (2, 3, 3, 3, 4, 4, 4, 4):
        for _ in range(8):   # 2 s per state value at 0.25 s ticks
            status = manager.evaluate(evidence(beacon_visible=False, beacon_hold_state=state), t)
            t += 0.25
            assert status['owner'] == 'px4_beacon', (state, t)
            assert status['beacon']['status'] == 'recovering'
            assert status['beacon']['hold_state'] == state


def test_lost_hands_back_immediately_even_inside_gap_tolerance():
    # Review Focus 2
    manager = MissionManager()
    _px4_owner(manager)
    status = manager.evaluate(evidence(beacon_visible=False, beacon_hold_state=3), 2.25)
    assert status['owner'] == 'px4_beacon'
    status = manager.evaluate(evidence(beacon_visible=False, beacon_hold_state=5), 2.5)
    assert status['owner'] == 'a8mini'
    assert status['beacon']['status'] == 'not_visible'


def test_stale_evidence_during_recovery_hands_back_after_gap_tolerance():
    # Review Focus 4
    manager = MissionManager()
    _px4_owner(manager)
    t = 2.25
    status = manager.evaluate(evidence(beacon_visible=False, beacon_hold_state=4), t)
    assert status['owner'] == 'px4_beacon'
    while t < 2.25 + 2.9:
        t += 0.25
        status = manager.evaluate(evidence(beacon_visible=None, beacon_hold_state=None), t)
        assert status['owner'] == 'px4_beacon', t
    status = manager.evaluate(evidence(beacon_visible=None, beacon_hold_state=None), t + 0.5)
    assert status['owner'] == 'a8mini'


def test_layout_zero_firmware_keeps_the_timer_behaviour():
    manager = MissionManager()
    _px4_owner(manager)
    t = 2.25
    while t < 2.25 + 2.9:
        assert manager.evaluate(evidence(beacon_visible=False), t)['owner'] == 'px4_beacon'
        t += 0.25
    assert manager.evaluate(evidence(beacon_visible=False), t + 0.5)['owner'] == 'a8mini'


def test_status_reports_prediction_and_time_in_state():
    manager = MissionManager()
    _px4_owner(manager)
    status = manager.evaluate(evidence(beacon_visible=False, beacon_hold_state=3,
                                       beacon_pred_m=[0.12, -0.05], beacon_t_state_s=0.8), 2.25)
    assert status['beacon']['pred_m'] == [0.12, -0.05]
    assert status['beacon']['t_state_s'] == 0.8
    assert status['beacon']['hold_active'] is None or status['beacon']['hold_active'] is True
```

If the file's `evidence()` helper does not accept arbitrary keyword overrides, extend it to `def evidence(**overrides): return {**BASE, **overrides}` style (read it first; keep existing callers working).

- [ ] **Step 2: Run the tests to verify they fail**

Run: `python3 -m pytest -q -p no:cacheprovider /Users/sshakuf/Development/SpinAir/DroneSpinAirCam/tests/test_mission_manager.py`
Expected: `test_recovery_states_keep_px4_owner...` FAIL (owner flips to a8mini after 3 s); `test_lost_hands_back_immediately...` FAIL (owner stays px4 until the timer).

- [ ] **Step 3: Implement**

In `MissionManager.evaluate`, replace the block from `beacon = telemetry_ok and evidence.get("beacon_visible") is True` through the `beacon_present = (...)` assignment with:

```python
        beacon = telemetry_ok and evidence.get("beacon_visible") is True
        hold_state = evidence.get("beacon_hold_state") if telemetry_ok else None
        # PX4 (firmware with IRCAM layout 1) reports its own recovery: coast / predict /
        # seek keep the beacon "present" without any visible frame, and lost hands back
        # at once. Older firmware (hold_state None) falls back to the gap timer below.
        recovering = hold_state in (2, 3, 4)
        gave_up = hold_state == 5
        if beacon or recovering:
            self._beacon_last_valid = now
        if gave_up:
            self._beacon_last_valid = None
        # Debounce: the beacon message stream is bursty (30 Hz while a spot is seen,
        # ~1 Hz heartbeat otherwise), so treat the beacon as present if it was valid
        # within the gap tolerance. Prevents acquisition never completing and the
        # owner flapping on brief dropouts.
        beacon_present = (self._beacon_last_valid is not None and
                          0 <= now - self._beacon_last_valid <= c.beacon_gap_tolerance_s)
```

Replace the `"beacon": {...}` entry of the returned dict with:

```python
            "beacon": {"status": ("recovering" if recovering else "visible" if beacon_present
                                  else "not_visible" if evidence.get("beacon_visible") is False or gave_up
                                  else "unknown"),
                       "hold_active": evidence.get("beacon_hold_active"),
                       "hold_state": hold_state,
                       "pred_m": evidence.get("beacon_pred_m") if recovering else None,
                       "t_state_s": evidence.get("beacon_t_state_s") if hold_state is not None else None},
```

Update the `MissionConfig.beacon_gap_tolerance_s` comment to say the timer is the fallback for firmware without layout 1 and the stale-link backstop otherwise.

- [ ] **Step 4: Run the manager and runtime tests**

Run: `python3 -m pytest -q -p no:cacheprovider /Users/sshakuf/Development/SpinAir/DroneSpinAirCam/tests/test_mission_manager.py /Users/sshakuf/Development/SpinAir/DroneSpinAirCam/tests/test_mission_runtime.py /Users/sshakuf/Development/SpinAir/DroneSpinAirCam/tests/test_mission_api.py`
Expected: all PASS (the runtime writes `DF_TGT_HOLD_EN` from `owner == px4_beacon`, so no runtime change is needed; these tests confirm nothing else broke).

- [ ] **Step 5: Commit**

```bash
git -C /Users/sshakuf/Development/SpinAir/DroneSpinAirCam add pipeline/mission_manager.py tests/test_mission_manager.py
git -C /Users/sshakuf/Development/SpinAir/DroneSpinAirCam commit -m "mission_manager: keep PX4 as owner through coast/predict/seek, hand back on lost

With the Sep 22 firmware the ground flipped DF_TGT_HOLD_EN off 3 s after
the last beacon frame, which would abort a PX4 recovery that can last 9 s.
PX4 now reports its state; recovery states count as beacon present and
LOST hands back immediately. Layout-0 firmware keeps the timer.

Co-Authored-By: Claude Fable 5.1 <noreply@anthropic.com>"
```

---

### Task 4: Operator guidance "stop the mothership and raise"

**Files:**
- Modify: `pipeline/operator_guidance.py:22-50, 70-90, 100-115`
- Test: `tests/test_operator_guidance.py`

**Interfaces:**
- Consumes: `status["beacon"]["hold_state"]` from Task 3.
- Produces: new stage `px4_recovering` (tone `warn`) while `phase == "beacon_centering"` and `hold_state in (3, 4)`; `simulate_stage("px4_recovering")` supported.

- [ ] **Step 1: Write the failing tests**

Append to `tests/test_operator_guidance.py`:

```python
def test_px4_recovery_tells_operator_to_stop_and_raise():
    px4 = status(active=True, phase="beacon_centering", owner="px4_beacon",
                 beacon={"status": "recovering", "hold_state": 3})
    both = {"source_tracked": True, "destination_tracked": True}
    stage = operator_stage(px4, both, None, 10)
    assert stage["stage"] == "px4_recovering"
    assert stage["tone"] == "warn"
    assert "stop" in stage["message"].lower() and "raise" in stage["message"].lower()
    px4["beacon"]["hold_state"] = 4
    assert operator_stage(px4, both, None, 10)["stage"] == "px4_recovering"


def test_coast_does_not_flash_the_recovery_warning():
    # Review Focus 5
    px4 = status(active=True, phase="beacon_centering", owner="px4_beacon",
                 beacon={"status": "recovering", "hold_state": 2})
    both = {"source_tracked": True, "destination_tracked": True}
    assert operator_stage(px4, both, None, 10)["stage"] == "px4_tracking"


def test_recovery_stage_can_be_simulated():
    from pipeline.operator_guidance import simulate_stage
    result = simulate_stage(status(), "px4_recovering")
    assert result["operator"]["stage"] == "px4_recovering"
    assert result["owner"] == "px4_beacon" and result["phase"] == "beacon_centering"
```

- [ ] **Step 2: Run the tests to verify they fail**

Run: `python3 -m pytest -q -p no:cacheprovider /Users/sshakuf/Development/SpinAir/DroneSpinAirCam/tests/test_operator_guidance.py`
Expected: first and third tests FAIL (`px4_tracking` returned; `KeyError` in `simulate_stage`).

- [ ] **Step 3: Implement**

In `operator_guidance.py`:

Add to the module docstring's stage list after `px4_tracking`:

```
    px4_recovering PX4 lost the beacon and is dead-reckoning back: stop the mothership, raise
```

Add to `STAGES` after `"px4_tracking"`:

```python
    "px4_recovering": {"tone": "warn", "message": "Beacon lost: STOP the mothership and raise the SpinAir to 0.5 m",
                       "detail": "PX4 is flying back to where the beacon was. A higher camera sees a wider footprint."},
```

In `operator_stage`, inside the `if phase == "beacon_centering":` branch, before the `alignment = ...` line add:

```python
        if (status.get("beacon") or {}).get("hold_state") in (3, 4):
            return _stage("px4_recovering", mission)
```

Add to `_SIMULATED_FLAGS` after `"px4_tracking"`:

```python
    "px4_recovering": {"active": True, "owner": "px4_beacon", "phase": "beacon_centering"},
```

- [ ] **Step 4: Run the tests to verify they pass**

Run: `python3 -m pytest -q -p no:cacheprovider /Users/sshakuf/Development/SpinAir/DroneSpinAirCam/tests/test_operator_guidance.py`
Expected: all PASS.

- [ ] **Step 5: Commit**

```bash
git -C /Users/sshakuf/Development/SpinAir/DroneSpinAirCam add pipeline/operator_guidance.py tests/test_operator_guidance.py
git -C /Users/sshakuf/Development/SpinAir/DroneSpinAirCam commit -m "operator_guidance: px4_recovering stage asks to stop the mothership and raise

The fans cannot beat the carrier (the 0.21 m loss in log_128 was the
vehicle dragged at 0.3 m/s against its command) and the camera footprint
grows with height, so the operator action on PREDICT/SEEK is to stop and
raise. COAST is too short to announce.

Co-Authored-By: Claude Fable 5.1 <noreply@anthropic.com>"
```

---

### Task 5: Document the contract

**Files:**
- Modify: `documentation/px4-link.md` (the IRCAM section around lines 76-121)
- Modify: `documentation/mission-control.md:55` (phase/stage list)

- [ ] **Step 1: Update px4-link.md**

In the IRCAM `DEBUG_FLOAT_ARRAY` section, add the layout-1 table (`data[7..12]` as in Global Constraints, with the state and loss-kind enums) and replace the `DF_TGT_WINCH_H`, `DF_TGT_VP/VI/AMAX` parameter mentions (lines 118-121, which refer to an abandoned branch) with the real recovery parameters: `DF_TGT_SCR_LO, DF_TGT_COAST_T, DF_TGT_PRED_T, DF_TGT_DR_BIAS, DF_TGT_SEEK_T, DF_TGT_SEEK_EXT, DF_TGT_VLOW, DF_TGT_ALOW, DF_TGT_AHI, DF_TGT_LIM_EN, DF_TGT_H_MIN` with their one-line meanings from the spec section 4.

- [ ] **Step 2: Update mission-control.md**

In the stage list at line 55 add `px4_recovering` between `px4_tracking`/`locked` and `beacon_lost`, with: "PX4 lost the beacon and is dead-reckoning back (predict/seek); operator stops the mothership and raises. Ground keeps PX4 as owner until PX4 reports lost."

- [ ] **Step 3: Commit**

```bash
git -C /Users/sshakuf/Development/SpinAir/DroneSpinAirCam add documentation/px4-link.md documentation/mission-control.md
git -C /Users/sshakuf/Development/SpinAir/DroneSpinAirCam commit -m "docs: IRCAM layout 1 and the px4_recovering operator stage

Co-Authored-By: Claude Fable 5.1 <noreply@anthropic.com>"
```

---

## Self-review

**Spec coverage.** 6.1 parser: Task 1. 6.2 manager: Task 3 (runtime needs no change; its flag write follows the owner). 6.3 guidance: Task 4. 6.4 UI: scoped out and stated in Global Constraints with the JSON contract the UI will consume. Snapshot plumbing (implied by 6.1 to 6.2): Task 2. Docs: Task 5.

**Type consistency.** Report keys `hold_state, pred_n_m, pred_e_m, t_state_s, loss_kind, height_m` (Task 1) feed snapshot keys `beacon_hold_state, beacon_pred_m, beacon_t_state_s, beacon_loss_kind` (Task 2), consumed by name in Task 3; status keys `beacon.hold_state, pred_m, t_state_s` consumed by Task 4 (`hold_state` only).

**Review Focus pins.** 1 -> `test_layout_one_with_bad_state_falls_back_to_unknown` (Task 1). 2 -> `test_lost_hands_back_immediately_even_inside_gap_tolerance` (Task 3). 3 -> `test_recovery_states_keep_px4_owner_without_any_beacon_frame` (Task 3). 4 -> `test_stale_evidence_during_recovery_hands_back_after_gap_tolerance` (Task 3). 5 -> `test_coast_does_not_flash_the_recovery_warning` (Task 4).
