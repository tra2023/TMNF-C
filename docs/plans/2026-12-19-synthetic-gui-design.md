# Synthetic World + Win32 3D GUI Design

Date: 2026-12-19
Status: Accepted

## Understanding Summary

- Build a minimal native Windows GUI in C that lets the user drive a car with the keyboard.
- The car must run through the real TMNF-C engine physics: `World_Create`, the Model6 vehicle force path, and the zone physics step.
- No TrackMania installation, game assets, generated game mask, or captured snapshots are available, so all required physics assets are fabricated synthetically at runtime.
- The view is a simple software-rendered 3D perspective scene in a native Win32 window.
- The implementation uses only C, Win32, and GDI, with no third-party libraries.
- The existing engine library keeps its behavior; its existing snapshot validation remains in force.

## Assumptions

- A synthetic vehicle snapshot and synthetic track are acceptable inputs for exercising the real vehicle physics, even though they do not reproduce an official TrackMania car or track.
- The initial synthetic tuning only needs to be stable and controllable; exact handling parity with the retail game is not required.
- The GUI is a single-player local application with one world and one vehicle.
- Target machines are Windows with a normal desktop session and a writable user profile or temp directory.
- Visual fidelity is secondary; readable geometry and a stable frame rate matter more than polish.

## Explicit Non-Goals

- Real game assets, real track files, car models, textures, menus, sound, or multiplayer.
- Track editing, checkpoint/lap logic, AI drivers, replay capture, or reward logic.
- Non-Windows platforms.
- Replacing or simplifying the engine's physics with a custom arcade car model.
- Catching or replacing snapshot validation inside the engine.

## Decision Log

| Decision | Alternatives considered | Rationale |
| --- | --- | --- |
| Use a full synthetic vehicle snapshot with the real `World_Create`/Model6 path | Custom arcade car integrated directly into a small loop | Preserves the real engine vehicle behavior the engine exists to provide; the custom car would bypass most of the codebase. |
| Generate synthetic assets at runtime in C | Check binary assets into the repository; restore Python asset tools | Keeps the repository source-only and self-contained, with no generated binaries. Runtime generation also keeps the files and expected hashes in sync. |
| Store generated assets under `%LOCALAPPDATA%\TMNF-C\synthetic\`, falling back to the temp directory | Write relative to the current working directory or build directory | Works regardless of where the executable is launched from and does not require write access to the installation/build directory. |
| Use a fixed 160×160 m arena with walls, ramps, and marker boxes | Flat infinite plane; generated terrain | Provides boundaries and visual cues while keeping track serialization deterministic and simple. |
| Generate a zero-filled local game-mask header and compile with `TMNF_LOCAL_GAME_MASK` | Abandon the engine asset gate; require a real game mask | Satisfies `World_Create`'s availability gate without game data. Synthetic vehicle materials leave fake-contact lookup disabled, so the zero mask does not affect physics. |
| Drive with a fixed 100 Hz simulation loop and a `QueryPerformanceCounter` accumulator | Variable timestep; lockstep with rendering | Matches the engine's expected tick duration and keeps physics deterministic and frame-rate independent. Cap catch-up at 25 steps per frame to avoid a stall spiral. |
| Map keys through the existing input mapper and physics sequence | Set vehicle inputs directly; call `CSceneVehicleCar_ComputeForces` manually | Reuses the same input and step order as the engine's existing physics/vec-env harness. |
| Use `World_Respawn` for **R** and keep the race timer running | Recreate the world; reset only position | Uses the engine's respawn path, resets car/rigid-body state, and avoids reallocating engine state. Matches documented in-race respawn behavior. |
| Render with Win32 GDI and a software DIB rasterizer using painter's algorithm | Direct3D/OpenGL; GDI-only 2D | Meets the no-third-party/native constraint and still provides a usable 3D chase view. Sorting artifacts are acceptable. |
| Use a fixed 960×600 window | Resizable window; fullscreen | Avoids resize/swap-chain and DIB-reallocation edge cases for the minimal first version. |
| Verify with a headless `--self-test` plus manual launch checks | Manual launch only | Gives objective checks for snapshot validity, movement, steering, braking, reset, and numerical stability. |

## Architecture

### Files

- `gui/synthetic_assets.c`, `gui/synthetic_assets.h`
  - Creates the synthetic asset directory and files.
  - Serializes the synthetic `TMNFTRK1` v3 track and `TMNFM6G1` v4 vehicle snapshot.
  - Computes payload hashes and fills the matching header fields.
- `gui/render.c`, `gui/render.h`
  - Owns the software DIB, camera math, triangle clipping/projection, shading, sorting, rasterization, and HUD drawing.
- `gui/main.c`
  - Program entry point, `--self-test` handling, Win32 window and message loop, keyboard state, fixed-step simulation, camera update, and shutdown.
- `CMakeLists.txt`
  - Adds the Windows-only `tmnf_gui` executable target.
  - Generates the zero-filled local game-mask header and supplies `TMNF_LOCAL_GAME_MASK` to the engine build.
  - Links the GUI against the existing engine library, `gdi32`, and `user32`.

### Synthetic Assets and Startup

At startup, the GUI resolves the asset directory to `%LOCALAPPDATA%\TMNF-C\synthetic\`, falling back to the temp directory. A version marker controls regeneration: assets are rewritten when missing or written by a different generator version. Generation is deterministic and no binary assets are checked in.

The synthetic track is a fixed 160×160 m arena containing:

- a flat floor and start pad;
- four boundary walls;
- two ramps;
- several marker boxes for visual reference.

The generator builds all 12 `TMNFTRK1` sections (static entries, surfaces, meshes, vertices, faces, nodes, material indices, the 31-entry physical material table, collision pairs, transforms, water header, and raw bytes), computes the payload SHA-256, and fills the version 3 header with the expected engine executable SHA and track hash. The generated track hash is passed as the expected hash to `TmnfTrack_Load`.

The synthetic vehicle is a version 4 `TMNFM6G1` snapshot containing:

- the car, tuning, four wheels, dyna parameters, and state blocks;
- all 23 required curves (21 active plus 2 primary);
- four gearboxes per tuning entry;
- the 31 ground IDs and synthetic ground-material table;
- a collision tree with a root and eight children: four wheel nodes and four body ellipsoids;
- `source_track_sha256` equal to the generated track header hash.

Values form a conservative, physically consistent car baseline with fake-contact materials disabled. The initial tuning is expected to receive a short tuning pass based on self-test and manual driving results.

The local game-mask header is generated as 128×128 zero bytes and included when the engine is compiled with `TMNF_LOCAL_GAME_MASK`. It only satisfies `World_Create`'s asset-availability check; no synthetic material references the mask.

If asset creation or writing fails, the GUI shows a Win32 error message and exits nonzero. Validation failures inside `TmnfTrack_Load` and `World_Create` remain fail-fast with the engine's existing diagnostics; there is no fallback vehicle or fallback world.

## Runtime Design

### Fixed-Step Simulation

The simulation runs at 100 Hz with `tick_ms = 10`. Each frame uses `QueryPerformanceCounter` to accumulate elapsed time, runs at most 25 fixed steps, and renders the latest state at the normal window frame rate. There is no state interpolation in the first version.

Each simulation tick performs the same sequence as the engine's existing physics harness:

1. Build a `TMNFRaceInputs` from the current key state and tick timestamp.
2. Call `CTrackManiaControlPlayerInput_UpdateVehicleStateFromInputs`.
3. Call `World_AdvanceTimer(world, 10)`.
4. Call `CHmsZoneDynamic_PhysicsStep2` on the world's physics world.

Driving therefore uses the real input mapper and Model6 force computation.

### Controls and Reset

Key state comes from `WM_KEYDOWN`/`WM_KEYUP` and is cleared on focus loss.

| Input | Action |
| --- | --- |
| W or Up | Accelerate |
| S or Down | Brake/reverse |
| A or Left | Steer left |
| D or Right | Steer right |
| R | Reset vehicle to start |
| Esc | Quit |

Pressing **R** calls `World_Respawn` with the initial spawn transform. This resets the car, its rigid body, and its placement and zeroes velocity, while the race timer continues. Holding **R** does not repeatedly trigger a reset.

### Window and Renderer

The GUI uses one fixed-size 960×600 Win32 window and GDI only. A 32-bit DIB section backs the client area. Pixels are written directly by the software renderer, HUD text is drawn with GDI onto the memory DC, and the completed frame is copied to the window with `BitBlt` in `WM_PAINT`.

Rendering pipeline:

1. Build triangles once from the synthetic track geometry (floor, walls, ramps, start pad, marker boxes) and from a simple car body box plus four wheel boxes matching the collision layout.
2. Derive the chase camera from the car's position and horizontal heading, placing it behind and above the car while keeping the camera upright through rolls and flips.
3. Transform vertices to view space, clip against the near plane, project to screen space, back-face cull, and flat-shade with a fixed light direction.
4. Sort remaining triangles by depth and scanline-fill them into the DIB.
5. Draw the HUD with speed in km/h, gear when available, and elapsed time.

The car has a distinct body color and dark wheels so steering and orientation are easy to see. Painter's-algorithm sorting artifacts are accepted for this minimal view. Closing the window or pressing **Esc** ends the message loop and cleanly destroys the world, track, and GDI resources.

## Error Handling and Edge Cases

- Missing/unwritable asset directory: report with a Win32 error message and exit nonzero.
- Engine snapshot/track validation failure: propagate the existing fail-fast behavior with no fallback.
- Window, DIB, or GDI object creation failure: report the error and exit nonzero.
- Focus loss: clear all held keys so the car does not keep accelerating or steering in the background.
- Long frame stall: cap accumulated catch-up at 25 steps so simulation time does not run away.
- Repeated reset key: edge-trigger reset rather than resetting every held tick.
- Non-finite simulation state: surfaced by the headless self-test; manual testing covers ramps, walls, and flipping.

## Testing Strategy

### Headless Self-Test

`tmnf_gui --self-test` uses the same asset generation, track loading, and world creation path without opening a window. It simulates a short scripted sequence and checks:

- all car position, velocity, and orientation values remain finite;
- sustained throttle moves the car forward a meaningful distance;
- steering changes heading and lateral position;
- braking and reverse produce the expected speed response;
- reset returns the car near the start pose with negligible velocity;
- the car stays inside the arena bounds during the scripted run.

Thresholds are deliberately loose: the test detects broken snapshots, inverted axes, and numerical blow-ups, not handling quality.

### Manual Verification

- Launch `tmnf_gui.exe` from the build directory and from an unrelated working directory.
- Drive forward, brake, reverse, and steer left/right.
- Drive over ramps and into walls to confirm collision response.
- Press **R** while moving and while upside down; confirm return to start.
- Alt-tab/focus loss releases held keys.
- **Esc** and window close shut down cleanly.

### Implementation Checkpoints

1. Synthetic asset generator plus passing `--self-test` (no window).
2. Win32 window, input handling, fixed-step physics loop, reset, and clean shutdown.
3. Software 3D renderer, HUD, manual driving pass, and tuning adjustment if needed.

## Risks

- **Fabricated tuning quality:** the first synthetic tuning may be unstable or unpleasant to drive. This is contained by the self-test and a short tuning pass, without changing engine code.
- **Strict snapshot validation:** any format/count mismatch fails fast. The generator must follow the current `world.c`/`track.c` validation logic exactly.
- **Synthetic track collision assumptions:** track sections must satisfy the loader's section ordering, alignment, material, and hash checks before physics can start.
- **Painter's-algorithm artifacts:** overlapping ramps/walls may sort imperfectly. Acceptable for the minimal viewer; a z-buffer is out of scope unless it prevents basic visibility.
- **Engine fatal exits:** `World_Create` terminates on invalid snapshots rather than returning an error, so a malformed generated asset cannot be caught by the GUI. Self-test catches this during development.
