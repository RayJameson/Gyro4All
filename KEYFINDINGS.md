# Gyro4All MGSV: Key Findings Summary

## Objective
Native gyro support for MGS V: The Phantom Pain (`mgsvtpp.exe`, x64, v1.0.15.4 EN, Steam/Proton on Linux).
- Gyro must turn the in-game camera with mouse-like responsiveness while the camera stays attached to the character.
- Gamepad glyphs must remain; no stick emulation.
- F10 panel should eventually work.

## Requirements
- Single-player only (never MGO/FOB with gyro).
- User rejects stick emulation: "it feels like gyro emulating the stick which is not desirable. I want the responsiveness of a mouse but with gamepad glyphs and such".
- Native only (recommended) — reverse-engineer the camera/mouse path and inject natively rather than synthesizing mouse events.
- Menu must "work as it should"; F10 panel should work eventually.

## Codebase Structure
- `/src/engines/tpp/tpp_engine.cpp` — the MGSV module (hooks, injection, diagnostics)
- `/src/core/writewatch.cpp/.hpp` — diagnostic address watch
- `/src/core/xinput.cpp` — XInput hook and stick fallback injection
- `/src/core/host.cpp` — `apply()` flow, stick fallback, settings
- `/src/core/engine.hpp` — `EngineFrame`/`Engine` contract
- `/src/core/hooks.hpp` — `hook_function`, import hooks

## Camera Model (established from decompilation)
- `0x111CBA0` (outer object; `param_1 = camera+0x20`) calls `FUN_14179e7e0` at `0x111D32E`, which calls `FUN_14101c3f0(outer, q)`.
- `FUN_14101c3f0` composes `q` into `outer+0x90` (= `camera+0xB0`) using `outer+0xC0`, i.e. `b0 = f(q, c0)`.
- `UpdateCamera` (`0x1115ED0`): `b0 = 1b0*b0`, `c0 = 1b0*c0`; it never reads `+0x348`/`+0x328`; a before/after probe proved it does not change `b0/c0/1b0` when `+0x1B0` is identity.
- `+0x1B0` is written by `mgsvtpp.exe+0x127B2F7` (`movaps [rax+0x190], xmm1`, `rax = camera+0x20`) from a value, with callers incl. `0x111D17B`; it is a per-frame reset/compose, not the look input.

## Input Path (mapped)
`WM_INPUT → FUN_14053adf0` (window proc) → `FUN_141a45540` → `FUN_141a45860` (mouse handler) fills event struct `DAT_142c6c6d8` (cursor x/y `+0x0c/0x0e`, width/height `+0x10/0x12`, mouse dx/dy as shorts `+0x14/0x16`, wheel, buttons `+0x00/+0x04`, button data `+0x18`) and dispatches via `FUN_140031af0` (list `DAT_142b5a5f0`; one listener, vtable `0x1420A9DF8`, handler `0x31EE0`).
- Mouse listener: vtable `0x1422951F0`, handler `FUN_1409c5e10` (stores cursor ptr at +0x20, atomically adds scaled dx/dy to +0x28/+0x2c via `FUN_140021e40`, an `int` fetch_add).

## Injection Attempts and Outcomes

| Build | Approach | Outcome |
|-------|----------|---------|
| 8–10 | `+0x1B0` write | Per-frame reset; not the look input |
| 21–22 | Mouse element injection (`+0x28/+0x2c`) | Accumulator never reset; values ~1.1e9; dead stores |
| 23 | Look quaternion `q` injection | Turns menu camera only; limited arc in gameplay |
| 24 | Remove outer gate, write to `outer+0x90` | Injection reaches some camera objects; `g_outer` tracks different outer than gameplay |
| 28 | Accumulate ALL seen outers, write quat to each `+0x90` | Injection reaches some camera objects (heap shifts); camera still doesn't turn in gameplay |

## Diagnostic Logs (build 28, gyro active)
- `gyro enabled=1 motion=1 calib=0 samples=21616 still=0 bias=(0.23 -0.25 -0.33)`
- `tpp: look injected yaw=… pitch=… q=(…)` — every frame
- `applied yaw=32.0 pitch=87.4` — per-frame applied turn
- Camera heap addresses shift each frame (`0x5DA2B0A0 → 0x5E310480 → 0x5FA2B0A0`) — injection reaches some camera objects
- **BUT**: camera does not turn in gameplay

## Root Issue (not yet resolved)
The turned quaternion reaches some camera's `+0x90` state, but `UpdateCamera` (`0x1115ED0`) recomposes `b0 = 1b0*b0`, `c0 = 1b0*c0` each frame — it may overwrite or ignore our write. The gameplay camera's `outer` (`0x5E629A40` seen in diagnostics) differs from the one `g_outer` tracks (`0x5E629A20`), and the quaternion composition order/signs may be wrong for this game's coordinate system.

## Next Steps (what actually needs doing)
1. **Read `UpdateCamera` decompile** (`/tmp/opencode/decompile2.log`) to understand how `b0`/`c0` at `+0xB0`/`+0xC0` are computed each frame, and verify whether writing to `+0x90` propagates through that computation.
2. Check the **quaternion composition order** (left-multiply vs right-multiply) and **signs** of yaw/pitch relative to the game's coordinate system.
3. Verify the **exact offset** (`+0x90` vs `+0xB0` vs `+0xC0`) that `UpdateCamera` reads from, and whether our write reaches the right state.
4. If the composition order/signs are wrong, flip them (the `gyro_delta` function currently does yaw about world +Y by `-yaw`, pitch about +X by `+pitch`; may need sign flips).
5. Test in-game after each adjustment.

## Files Modified (git commits)
- `7e2f3e9` — inject gyro into look quaternion unconditionally per-frame (no outer gate)
- `684c00f` — fix the outer logging (g_controller not in scope)
- `f5dd1f5` — also write injected quat to outer+0x90 (gameplay camera state)
- `803f911` — accumulate all seen camera outers and inject quat to each +0x90

## What Was Skipped/Risks
- No Windows machine: builds go through GitHub Actions on fork `RayJameson/Gyro4All`, branch `tpp-mgsv`.
- Hardware breakpoints on this game repeatedly coincided with crashes; only one hit was ever obtained.
- Prefer hook-based instrumentation (MinHook) over writewatch debug-register watches.
- The mouse-element accumulator (`+0x28/+0x2c`) was never reset, making that path dead.
- The `+0x1B0` path was a per-frame reset, not the look input.
- Builds 13–24 all pushed green on `tpp-mgsv` CI, but not all resulted in working gyro.
- F10 panel not rendering initially (MGSV presents a D3D10 swapchain under Wine/DXVK); later confirmed working.
- Menu/pause gating absent (`sees_menus()` false; `read_frame` always `in_game=true, view_id=1`).
- User chose **Native only (recommended)** for the injection approach.

## Build Flow
1. Commit/push to fork `RayJameson/Gyro4All`, branch `tpp-mgsv`
2. `gh run list --repo RayJameson/Gyro4All --limit 1`
3. `gh run download <id> -n gyro4all-release --dir /tmp/opencode/mgsv-buildN`
4. `unzip -oq Gyro4All-v1.17.0.zip -d x64`
5. Kill game; copy `x64/winmm.dll` to `MGS_TPP/`
6. Relaunch with Proton Experimental
7. Wait ~100 s for gyro to initialize and logs to appear