# DEVLOG

Running log of non-obvious decisions and session changes. For architecture and
frame decodes see `CLAUDE.md` and `PROJECT.md`.

---

## Branch model (established 2026-05-29)

Previous setup had many stale `fix/*` branches that were really just one
accumulated dev line. Replaced with a flat model:

| Branch | Purpose |
|---|---|
| `dev` | **Mainline.** All work lands here. Branch off it, merge back. |
| `master` | Tracks upstream OVMS core. Pull occasionally for bugfixes. |
| `feat/kcan-periodic-refresh` | **Parked.** Periodic KCAN wake for passive metric refresh while parked. Not yet integrated — needs on-car test. |

**Upstream intent:** code *may* go upstream eventually. Follow upstream rules
(no metric defaults in constructor, etc.) unless there is a specific reason not
to. The no-ctor rule in particular was already respected in 2026-05-29 work.

---

## 2026-05-29 — `v.e.hvac` stale metric fix

**Problem:** `v.e.hvac` would stay `true` in HA after parking the car because
`0x5EA` (the source) only broadcasts while ignition is on. When KCAN sleeps the
metric freezes at its last value.

**Two-part fix (both on `dev`):**

### 1. `544b2a04` — clear hvac on KCAN idle (runtime)

In `Ticker1`, when `just_went_idle` fires (KCAN silent for
`VWEGOLF_BUS_TIMEOUT_SECS = 10s`), set `ms_v_env_hvac = false`. Safe because
OEM HVAC requires the car powered up (KL15), which keeps KCAN alive. Unlike
`charge_inprogress`, hvac cannot be active while KCAN is sleeping.

### 2. `9a551526` — fire `just_went_idle` on first boot (cold-start retained MQTT)

`m_bus_idle_ticks` previously initialised to `VWEGOLF_BUS_TIMEOUT_SECS`. After
a cold boot with no KCAN traffic the counter increments past the threshold and
`just_went_idle` never fires, leaving any retained MQTT `true` from the
previous session on the broker.

Fix: initialise to `VWEGOLF_BUS_TIMEOUT_SECS - 1`. First Ticker1 tick with no
KCAN frames increments to exactly the threshold → `just_went_idle = true` →
hvac cleared → MQTT broker receives fresh `false`, overwriting retained value.
If KCAN is active at boot, `IncomingFrameCan3` resets the counter to 0 before
Ticker1 fires, so the trigger is suppressed — correct, since live `0x5EA`
frames will set hvac properly.

---

## 2026-05-29 — Module housekeeping

- `/store` was 100% full (896 kB `refresh.crtd` + two empty siblings from an
  April capture accidentally written to `/store` instead of `/sd`). Deleted.
- Log level is `verbose` — generating ~550 MB of rotated logs on SD since
  May 5. Consider `log level info` when not actively debugging.
- Module had crashed twice (TWDT/ISR storm) before 2026-05-27 07:49 NZST.
  Has been stable since. MCP2515 hardware filter on FCAN (added earlier) is
  the active mitigation — next drive/charge cycle will confirm whether it holds.
- Current firmware: `3.3.005-1040-g9a551526` on `ota_1` (flashed 2026-05-29).
