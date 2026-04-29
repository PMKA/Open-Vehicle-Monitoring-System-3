# can2-3.3.005-917-g5ecab373-dirty_ota_0_main-20260429-022911.crtd — Capture Notes

## Capture info

| Field | Value |
|---|---|
| Firmware | `3.3.005-917-g5ecab373-dirty/ota_0/main` |
| Bus | can2 |
| Captured | 20260429-022911 |
| Duration | ~84s |
| Frames | 98810 |

## Sequence

Capture 22. FCAN (can2) charge stop sequence. Session was charging at 9 A when
capture started; capture covers the ramp-down and post-charge hold. Companion
captures: cap 20 (full session) and cap 21 (mid-session).

---

## Notes

### 0x569 OBC_AcInlet — charge stop ramp-down

170 frames over 84 s. Current decreases and charging flag clears:

| d[4] | d[5] | d[1] | Meaning |
|---|---|---|---|
| 0xf8 = 248 V | 0x09 = 9 A | 0x40 | 9 A × 248 V = 2232 W, charging |
| 0xf8 = 248 V | 0x08 = 8 A | 0x40 | 8 A × 248 V = 1984 W, charging |
| 0xf8 = 248 V | 0x00 = 0 A | 0x00 | 0 W, charging-active flag cleared |

The transition d[1]: 0x40 → 0x00 marks the end of OBC charging. Voltage stays at
248 V throughout (EVSE line voltage still present on pilot; cable not yet unplugged).

### 0x594 ChargeManagement — stop sequence

167 frames. Covers the transition out of the sustained charge phase (b4=0x01,
b5=0x34) through post-charge hold and back to idle. Confirms 0x594 b4 and b5
clear to 0x00 in the idle state.
