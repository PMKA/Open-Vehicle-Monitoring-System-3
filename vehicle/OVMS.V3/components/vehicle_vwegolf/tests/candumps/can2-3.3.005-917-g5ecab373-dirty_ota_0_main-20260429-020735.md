# can2-3.3.005-917-g5ecab373-dirty_ota_0_main-20260429-020735.crtd — Capture Notes

## Capture info

| Field | Value |
|---|---|
| Firmware | `3.3.005-917-g5ecab373-dirty/ota_0/main` |
| Bus | can2 |
| Captured | 20260429-020735 |
| Duration | ~180s |
| Frames | 171401 |

## Sequence

Capture 21. FCAN (can2) mid-session snapshot during a sustained AC Type 2 charge.
Session was already in progress when capture started. Companion captures: cap 20
(full session) and cap 22 (stop sequence), same firmware, different sessions same
night.

---

## Notes

### 0x569 OBC_AcInlet — steady-state charging

356 frames over 180 s. Entire capture is steady-state charging at:

| d[4] | d[5] | d[1] | Meaning |
|---|---|---|---|
| 0xf8 = 248 V | 0x09 = 9 A | 0x40 | 9 A × 248 V = 2232 W, charging-active |

No voltage transients (session mid-point; EVSE already settled). Confirms 9 A is
the sustained draw in this session; no current variation observed.

### 0x594 ChargeManagement — steady-state

355 frames. b4=0x01, b5=0x34 throughout (same Phase 2 pattern as cap 20 from
t=132s onward). Confirms b4 value is stable during sustained charging.
