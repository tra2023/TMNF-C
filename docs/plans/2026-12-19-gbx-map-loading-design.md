# Loading and Playing GBX Map Files

Date: 2026-12-19  
Status: Implemented

## Understanding Summary

- The Windows GUI should open ordinary TrackMania `.Gbx` map files and drive them with the existing TMNF-C vehicle physics.
- No TrackMania installation or game asset packs are required.
- The existing synthetic arena remains the default startup scene and fallback.
- Maps can be supplied on the command line, opened with **Ctrl+O**, or dropped onto the window.

## Design

### GBX Reader (`gui/gbx_map.c`, `gui/gbx_map.h`)

- Parses the GBX container, skips header user data, and LZO1X-decompresses the map body.
- Locates the Challenge metadata chunk (`0x0304301F` / old id) and reads the map name, size, and block list.
- Handles the lookback string table, waypoint/nested chunks, and both TMNF/TMUF `.Challenge.Gbx` and TM2020 `.Map.Gbx` block lists.
- Converts blocks to simple world geometry using the common TrackMania grid: 32 m cells in X/Z and 8 m in Y, with direction-based quarter-turn pivots matching `CGameCtnBlock::GetMobilLoc`.
- TMNF Stadium block footprints and vertical unit offsets come from an embedded table (`gui/stadium_block_table.h`). Multi-cell blocks use their real footprint, and slopes/transitions use their vertical unit span to match the next block's height (e.g. `PlatformToRoadMain`, `CircuitSlopeStart/Straight/End`).
- Drivable road/platform/grass/dirt blocks become full-cell solid slabs. Slopes/ramps become wedge ramps whose rise is derived from their occupied vertical cells (border blocks subtract their extra wall unit). Decorative, wall, pillar, fence, and structure blocks are skipped.
- A grass ground plane marks the lowest ground-flagged block level. Spawn detection prefers real start blocks (`StartLine`, `StartFinish`, or names ending in `Start`) over slope/loop "start" pieces.

### Snapshot Integration

- The converted geometry is serialized as a normal `TMNFTRK1` v3 snapshot under `<asset_dir>/maps/<hash>.tmnftrack` and loaded through the existing `TmnfTrack_Load` validation path.
- A copy of the synthetic vehicle snapshot is written beside it with its `source_track_sha256` updated to the GBX file hash, so `World_Create` accepts the pair.
- The map source SHA-256 is used as the track snapshot hash.

### GUI Integration (`gui/main.c`, `gui/render.c`)

- Command line: `tmnf_gui.exe path\to\map.Gbx` starts directly on that map.
- **Ctrl+O** opens a file dialog; dragging a `.Gbx` file onto the window loads it too.
- Loading a new map creates a new world, transfers the track, destroys the old world, respawns at the detected start, resets the camera, and updates the window title.
- The renderer disables synthetic-arena markings/walls in map mode and supports extra block material colors. The draw-triangle budget was raised for larger maps.
- `tmnf_gui.exe --map-test map.Gbx` runs a headless load/settle/throttle check.

## Verification

- Existing `--self-test` and `--render-self-test` pass unchanged.
- Tested against real Nadeo A01-Race and GBX.NET TMF/TMU/TM2020 fixture maps plus local TM2020 autosaves: parsing, spawn placement, settling, and throttle movement are finite and directional.
