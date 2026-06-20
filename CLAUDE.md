# CLAUDE.md

Build/framework/capture → `docs/dev-guide.md`.

## Project

OVMS3 fork, VW e-Golf. ESP32 telemetry/ctrl via CAN. Focus: `vehicle/OVMS.V3/components/vehicle_vwegolf/`.

**App** = OVMS Connect by CrashOverride2 (iOS/Android). Metric names, cmd behavior, timing → target this app.

**OBD port** = Diag CAN, ign-on only. Remote (clima/wake/lock/charge) needs KCAN via J533 harness. e-Golf via J533, not direct ECU.

**BAP** = VW *Bedien-/Anzeigeprotokoll*. KCAN, not ISO-TP/UDS. No std poller — direct frame build. Refs: `vehicle/OVMS.V3/components/vehicle_vwegolf/docs/vw-bap-protocol.md`, `…/docs/clima-control-bap.md`.

**Ext RE:** https://github.com/thomasakarlsen/e-golf-comfort-can — primary KCAN/BAP ref.

**Validate:** All CAN decodes must be confirmed against real captures before flashing. Do not add signal decodes based on spec guesses or AI inference alone — capture first, decode second.

## e-Golf bus map

- CAN2 (`m_can2`, FCAN): powertrain — BMS, VIN, range (J533-bridged); OBC charge frames (0x569, 0x594) are **FCAN-native** — KCAN sleeps during AC charging
- CAN3 (`m_can3`, KCAN): convenience — speed, SoC, charge, body, clima; silent during AC/DC charging
- Prefix: `xvg` (CLI/cfg/metrics)
- KCAN/BAP capable: wake · clima start/stop · temp/dur · min charge · profiles · horn/indicator

## FCAN hardware filter — slot map (authoritative)

MCP2515 has 6 filter slots. Current assignment (must be kept in sync with `SetFcanFilter` in `vehicle_vwegolf.cpp`):

| Slot | Buffer | Frame ID | Signal |
|------|--------|----------|--------|
| filter[0] | RXB0 | 0x131 | SoC (BMS) |
| filter[1] | RXB0 | 0x5F5 | Range estimate (needed on FCAN during charging when KCAN silent) |
| filter[2] | RXB1 | 0x191 | BMS current/voltage |
| filter[3] | RXB1 | 0x2AF | Trip energy |
| filter[4] | RXB1 | 0x594 | OBC charge management (state/timer/type) |
| filter[5] | RXB1 | 0x569 | OBC AC inlet (voltage/current) |

**All 6 slots are used. Any change must update this table and the code together.** Regression risk: a rewrite of `SetFcanFilter` that doesn't preserve slots 4/5 silently kills charging metrics (0x594 dropped → state stuck at "stopped").

## Frame decode docs

**Single source:** `vehicle/OVMS.V3/components/vehicle_vwegolf/docs/vwegolf.dbc`. All signal definitions (CAN ID, bit pos, scaling, units, sender/receiver, comments). Other docs (PROJECT.md, captures.tsv, per-cap .md, BAP refs) reference signal names — DO NOT restate decode details. Re-statement = drift = bugs.

When a capture confirms a new signal: add to `vwegolf.dbc`, point cap notes at it.

## Code navigation

Use `rg` (ripgrep) for symbol/string lookup — fast, no token overhead:
```bash
rg 'IncomingFrameCan3' vehicle/OVMS.V3/components/vehicle_vwegolf/
```

Key entry points: `IncomingFrameCan3()` · `IncomingFrameCan2()` · `make_vehicle()` · `test_clima_all()`.

## CRTD captures — NEVER read whole

`.crtd` files = 10k–60k+ lines each. Reading whole = context burn for nothing.

**Use:** `vehicle/OVMS.V3/components/vehicle_vwegolf/tests/analysis/crtd.py` (in `.venv`).

API: `load(path, bus=N)` → `Capture` · `load_multi(path)` mixed-bus · `iter_frames`/`iter_crtd` stream · `trajectory_*`/`byte_stats`/`hexdump_window` · `gear_timeline`/`gear_windows` FCAN drive. README = mislabeled-bus list (`bus=N` explicit).

**Stimulus hunt helpers:**
- `transitions(records, off, mask=0xFF, shift=0)` → `[(t,prev,curr)]` on change. Bit/nibble/byte edges.
- `frame_rate(records)` → `FrameRate(count, span_s, mean_hz, median_gap_s, max_gap_s, long_gaps)`. Catch stale-rebroadcast / bus-sleep.
- `diff_window(cap, t_event, pre, post, ids=None)` → ranked `DiffEntry`s. Replaces apr7_*/cap_*/ack_check_recent boilerplate.
- `mux_split(records, off=0, mask=0xFF, shift=0)` → `{mux: records}`. 0x1A5554A8: `mask=0xF0, shift=4`.

**DBC decode:** `load_dbc()` → cantools DB · `cap.decode(dbc, fid, sig=None)` → `[(t,val),…]`. `fid`=hex str/int. `sig=None` → dict all sigs. Short/sentinel frames silently skipped. Hex key fmt: 3-char `<=0x7FF`, 8-char ext. DBC loaded `strict=False` (ChargeType/Port overlap intentional).

Pattern: throwaway script `tests/analysis/scratch/`, `.venv`, read output not frames.

## DBC regression test

`tests/analysis/test_dbc_decode.py` = pytest pinning per-cap `.md` ground truth (wheelspeed scale, gear nibble, SoC range, peak power) vs `vwegolf.dbc`. Silent DBC break → red test.

Run: `make -C vehicle/OVMS.V3/components/vehicle_vwegolf/tests pytest` (need `.venv` w/ cantools+pytest). Separate from C++ `make test` — C++ stays the push-gate, pytest is dev-only until cantools mandatory.

New cap-confirmed signal → add to `vwegolf.dbc` AND add assertion to `test_dbc_decode.py` citing `.md` section in docstring.

## Style

Google, 4sp, 100col. `.clang-format` in component dir.
```bash
clang-format -i vehicle/OVMS.V3/components/vehicle_vwegolf/src/*.{cpp,h}
```

## Naming

| Element | Pattern | Ex |
|---|---|---|
| Vehicle ID | 2+ UPPER | `VWEG` |
| Log tag | `v-` lower-dash | `v-vwegolf` |
| Cfg/metric prefix | `x` + 2+ lower | `xvg` |
| CLI ns | = prefix | `xvg` |
| Cfg instance | all lower | `cc-temp` |
| CLI subcmd | all lower | `xvg climate` |

## Branch model

This is a personal fork — no upstream PRs. All changes stay in `origin` (PMKA).

```
master          ← upstream only, never commit here
vwegolf-pmka    ← stable, always-flashable; only receives --no-ff merges
  └─ fix/description    one bug, merge within days
  └─ feat/description   one feature, merge when car-verified
  └─ pick/description   cherry-picks from sloth, reviewed before merge
```

**Rules:**
- Branch off `vwegolf-pmka` tip — never off `master` or mid-branch
- One logical change per branch — don't stack unrelated fixes
- Commit work-in-progress daily; don't leave changes floating in the working tree
- Never commit directly to `vwegolf-pmka` (exceptions: docs/CLAUDE.md only)
- Never rebase or force-push `vwegolf-pmka`
- Delete merged branches after merge

**Merge gate** — all three required before merging to `vwegolf-pmka`:
1. Native tests pass: `make -C vehicle/OVMS.V3/components/vehicle_vwegolf/tests test`
2. Firmware built and OTA flashed to module
3. Verified on car (or for code-only/docs changes, step 2 is sufficient)

Hooks: `fix/*`/`feat/*` push blocked unless native tests pass.

## Per-fix workflow

```bash
git checkout vwegolf-pmka
git checkout -b fix/short-description       # branch off stable tip
# ... edit, commit incrementally ...
make -C vehicle/OVMS.V3/components/vehicle_vwegolf/tests test   # gate
make -C vehicle/OVMS.V3 -j4                 # build
# OTA flash + verify on car
git checkout vwegolf-pmka
git merge --no-ff fix/short-description
git branch -d fix/short-description
git push origin vwegolf-pmka
```

## Upstream sync

Upstream changes go into `master` only. Cherry-pick into `vwegolf-pmka` selectively:

```bash
git fetch upstream
git checkout master && git merge upstream/master
git log master ^vwegolf-pmka --oneline      # scan for relevant changes
git cherry-pick <sha>                       # pick into vwegolf-pmka if needed
```

Do **not** merge `master` into `vwegolf-pmka` — that pulls in all upstream vehicle changes
and creates unreviewed diffs against our tested state.

## Picking from sloth remote

`sloth` = Andreas's fork (`slothish/ovms3-VWeGolf`). Cherry-pick signal discoveries; never merge whole branches.

```bash
git fetch sloth
git log sloth/vwegolf --oneline  # scan for new e-Golf finds
git show <sha> -- vehicle/OVMS.V3/components/vehicle_vwegolf/src/vehicle_vwegolf.cpp  # review diff
git cherry-pick <sha>
```

**Before cherry-picking any commit that touches `vehicle_vwegolf.cpp`:**
- Check `SetFcanFilter` — verify filter slots 4/5 stay as 0x569/0x594
- Check `IncomingFrameCan2/3` — verify OBC frames (0x569, 0x594) stay in Can2 handler
- Run native tests after pick: `make -C vehicle/OVMS.V3/components/vehicle_vwegolf/tests test`

Do not fast-merge his `vwegolf` branch — his workflow targets upstream, his filter slot history has diverged from ours.

## Code rules

- **State:** no static module-lvl vars — all in class members
- **Metrics:** never set default in ctor (breaks persistent metrics). Set only on real decode
- **Cfg:** instance names all lower (case-sens)
- **Cmds:** CLI ns = cfg prefix (`xvg`), all lower
- **Log:** single tag `v-vwegolf`, dashes not underscores
