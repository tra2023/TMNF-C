# TrackMania-like GUI Visual Upgrade Design

Date: 2026-12-19  
Status: Accepted

## Understanding Summary

- Upgrade the visual presentation of the existing synthetic Win32 driving GUI while leaving the real TMNF-C engine physics unchanged.
- Use a TrackMania-like style: a recognizable low-poly car, colorful track detailing, a polished chase camera, and restrained lighting/shadow effects.
- Keep primary visuals aligned with physics. Vehicle dimensions and wheel placement come from shared synthetic collision constants and live engine state; loaded track meshes remain authoritative.
- Add only non-colliding decorative geometry where cosmetic and collision geometry differ.
- Retain native C, Win32, and software GDI rendering with no third-party libraries.
- Target one local player, one world and vehicle, a fixed 960×600 window, 100 Hz physics, and 60 FPS rendering.

## Assumptions

- Synthetic assets remain acceptable; no TrackMania installation or original game assets are required.
- The existing fixed-step simulation, input mapping, snapshot validation, and fail-fast engine behavior remain unchanged.
- This is a visual upgrade, not a telemetry/dashboard-focused redesign.
- The application remains local-only, with no network activity, accounts, telemetry collection, or new privacy/security sensitive data.
- Generated assets remain under the existing per-user synthetic asset directory.
- Maintenance stays within the current small C codebase; no new asset toolchain or external runtime dependency is introduced.
- The 60 FPS target applies to the current development machine at 960×600. Detail will be reduced before changing the physics rate or rendering stack if profiling requires it.

## Explicit Non-Goals

- Real game assets, textures, sound, multiplayer, track editing, lap/replay systems, or AI drivers.
- Changing vehicle handling, collision response, asset hashes, or engine validation.
- A full telemetry dashboard, menu system, resizable-window work, or non-Windows support.
- Photorealistic rendering or a general-purpose 3D engine.

## Decision Log

| Decision | Alternatives considered | Rationale |
| --- | --- | --- |
| Prioritize vehicle and scene visuals | Live telemetry first; balanced GUI upgrade | The requested improvement is visual detail and accuracy, not a dashboard redesign. |
| Use a TrackMania-like low-poly style | Realistic simulation; technical visualization | Gives a recognizable car and colorful scene while remaining feasible in the software renderer. |
| Align primary geometry with physics | Visual-first approximations | Prevents the more detailed presentation from misleading users about collision and wheel state. |
| Keep decorative geometry non-colliding | Add new physics shapes | Preserves engine behavior and existing asset validation. |
| Retain C/Win32/GDI with no dependencies | Direct3D/OpenGL or third-party libraries | Matches the established native, self-contained constraint. |
| Use procedural low-poly geometry with a depth buffer | Retain painter sorting; load external meshes | Provides reliable overlaps and good visual accuracy without external asset maintenance. Painter sorting was rejected because detail increases artifact risk; external meshes were rejected for pipeline complexity and weaker self-containment. |
| Share synthetic body/wheel metrics between generation and rendering | Duplicate visual dimensions in the renderer | Keeps the visible primary envelope synchronized with the generated collision snapshot. |
| Use live wheel state for placement, steering, and spin | Animate wheels from keyboard input or road speed alone | Reflects actual suspension and wheel state, including reset and contact behavior. |
| Keep loaded track meshes authoritative | Replace the track with unrelated visual geometry | Preserves a direct relationship between visible surfaces and collision surfaces. |
| Use a smoothed, obstruction-aware chase camera | Fixed rigid camera; multiple camera modes | Improves readability without adding unnecessary controls or scope. Raycast pull-in reduces wall clipping. |
| Add one restrained track-projected contact shadow | Full shadow mapping; no shadow | Gives useful depth perception at low complexity. Shadow mapping is disproportionate for this renderer. |
| Preserve the compact HUD | Full telemetry redesign | Keeps this increment focused on vehicle and scene presentation. |
| Verify physics and asset bytes remain unchanged | Re-tune physics or regenerate different assets | Renderer work should not alter simulation behavior or deterministic inputs. |

## Final Design

### 1. Renderer Architecture and Data Flow

`gui/render.c` will retain ownership of the DIB, camera, clipping, projection, shading, rasterization, and HUD.

- Extend projected triangles with per-vertex view depth instead of relying only on average triangle depth.
- Allocate a floating-point depth buffer alongside the existing pixel buffer and clear it every frame.
- Submit track, car, and decorative geometry into one draw list. Remove painter sorting and the separate track/car rasterization passes.
- Interpolate `1/z` perspective-correctly during rasterization and depth-test each covered pixel before writing color and depth.
- Apply a small controlled depth bias or surface offset to coplanar road markings and similar decorations.
- Render the translucent contact shadow after opaque geometry with depth testing enabled and depth writes disabled.
- Preallocate pixel, depth, and geometry buffers. Keep capacity bounded and surface geometry overflow explicitly rather than silently corrupting output.
- Avoid per-frame heap allocations and unnecessary rebuilding of static decoration data.

At 960×600, the additional floating-point depth buffer requires approximately 2.2 MiB.

`gui/synthetic_assets.h` / `gui/synthetic_assets.c` will expose shared synthetic body and wheel metrics used by both snapshot generation and rendering. Refactoring these constants must not intentionally change generated bytes or hashes.

The renderer will only read world state. Live car position/rotation, wheel radius and offsets, suspension travel, real-time wheel bases, and rotation phase will drive dynamic geometry. No renderer path will mutate the world or vehicle.

### 2. Car Geometry

- Replace the current body boxes with a shaped low-poly chassis whose primary envelope follows the four synthetic body-collision ellipsoids.
- Add separate hood, cabin, bumpers, headlights, taillights, and a small spoiler as decorative geometry.
- Keep cosmetic details inside the established collision envelope where practical. Unavoidable mirror or spoiler overhangs are explicitly visual-only.
- Build wheels as 16-sided cylinders with dark tires and contrasting rims so rotation is readable.
- Derive wheel radius and lateral/longitudinal placement from `CSceneVehicleCarWheel`.
- Derive vertical travel from `real_time.damper_absorb`.
- Derive steering/orientation and spin from the real-time wheel bases and `rotation_phase`, rather than directly from held keys.
- Provide identity/rest-pose fallbacks for zero-initialized reset state and degenerate basis data.

### 3. Track and Scene Geometry

- Continue rendering actual `TmnfTrack` mesh faces as the authoritative track surfaces.
- Add non-colliding start-grid lines, floor lane/edge markings, ramp chevrons and side strips, wall caps/panels, and stronger material colors.
- Generate decorations from the same shared synthetic layout constants as the track.
- Offset or bias decorative surfaces to prevent z-fighting.
- Retain the gradient sky and flat low-poly shading, with tuned ambient/directional lighting and material colors for clearer panels and edges.

### 4. Camera, Shadow, and HUD

- Retain an upright chase camera with frame-rate-independent smoothing of eye position and look target.
- Add mild speed-based look-ahead without allowing the car to leave the useful view.
- Snap immediately after respawn or a large position discontinuity.
- Cast the desired camera boom against actual track triangles and pull the eye inward when obstructed.
- Add one restrained translucent contact shadow beneath the car. A downward ray against real track meshes determines the receiving surface and height fade.
- Reuse the track-raycast helper for camera obstruction and shadow projection.
- Preserve the compact speed/gear/time HUD and controls. Add only a small title/frame-rate indicator; do not introduce a full telemetry interface.

### 5. Error Handling and Edge Cases

- Allocation or GDI resource failure follows the existing diagnostic and cleanup path.
- Degenerate or non-finite render geometry and invalid raycast hits are skipped safely.
- Near-plane clipping remains in force for all submitted geometry.
- Geometry-buffer overflow is explicit and visible; it must not cause out-of-bounds writes.
- Camera smoothing snaps on reset and large teleports.
- Transparent shadows do not write depth; coplanar decorations use explicit bias.
- Focus-loss key clearing, fixed-step catch-up limits, Escape, and clean shutdown remain unchanged.
- Engine snapshot/track validation remains fail-fast with no fallback world or vehicle.

## Verification Strategy

1. Run the existing `tmnf_gui --self-test` before and after the work. Compare physics output and generated asset hashes; no physics or asset-byte change is intended.
2. Add focused renderer checks for depth ordering, near-plane clipping, degenerate triangles, and geometry-buffer limits.
3. Build with the existing CMake/Windows toolchain and address new compiler warnings.
4. Manually verify:
   - car body and wheel placement against collision behavior;
   - front-wheel steering, wheel spin, and suspension travel;
   - correct overlap of car, floor, ramps, walls, and markings;
   - contact shadows on different track surfaces and height fade;
   - camera smoothing, wall obstruction, and respawn snapping;
   - driving over ramps and into walls;
   - focus loss, Escape, window close, and clean resource cleanup.
5. Measure rendering performance at 960×600 while driving. If below target, reduce decorative segments/detail first and profile again.

## Risks

- **Depth-buffer rasterization errors:** perspective-incorrect interpolation or edge-function mistakes can produce crawling or missing pixels. Focused renderer checks and visual inspection mitigate this.
- **Coplanar decoration z-fighting:** controlled offset/bias is required, especially on the start pad and ramps.
- **Wheel-basis interpretation:** real-time bases and reset-state fallbacks must be validated visually against actual steering and suspension behavior.
- **Software-renderer cost:** depth testing and additional triangles may reduce frame rate. Preallocation, bounded detail, and profiling contain this risk.
- **Cosmetic/collision mismatch:** body panels and spoiler details may extend beyond individual ellipsoids. Primary envelopes stay aligned, and unavoidable overhangs remain explicitly visual-only.
- **Camera raycast cost or degeneracy:** the synthetic track is small, and invalid/degenerate hits are skipped; profiling will confirm the cost.
- **Accidental simulation changes:** shared-constant refactoring and renderer work must leave asset hashes and self-test physics output unchanged.

## Implementation Notes

- The depth buffer stores interpolated inverse depth, avoiding a per-pixel division. Small world-space depth biases are applied to vertex depths during submission.
- Background color and inverse-depth clears are combined into one pass. Opaque geometry renders before transparent geometry; the contact shadow does not write depth.
- Wheel circle and spoke trigonometry is cached per wheel submission. Degenerate wheel bases fall back to identity or a contact-normal basis.
- The main loop uses a message-aware high-resolution waitable timer. Older systems without that timer use a `Sleep(0)` compatibility path rather than a classic timer with default ~15.6 ms resolution. This avoids the approximately 30 FPS behavior caused by a default-interval `Sleep(1)`.
- Camera obstruction rays start at the car anchor, never the look-ahead target. Close hits use a bounded margin that cannot cross the surface, and the near plane shrinks for very close camera positions.
- A top-left edge-ownership rule prevents adjacent transparent triangles from blending shared edge pixels twice.
- `tmnf_gui --render-self-test` covers depth order in both submission orders, near-plane clipping, non-finite geometry, degenerate triangles, geometry-buffer overflow, close camera hits, look-ahead-inside-wall behavior, and shared transparent edges.

## Verification Results

- Release build completed successfully.
- Existing physics self-test: **PASS**, 2,050 ticks, with output identical to the pre-change baseline.
- Renderer self-test: **PASS**, including deterministic close-wall, look-ahead-inside-wall, and shared-transparent-edge regressions added after independent review.
- Broader CTest run: `physics_smoke`, `vehicle_compute_smoke`, and `gate_observation` passed. `synthetic_track_generate` and `local_asset_tools` could not start because `tools/make_track_fixture.py` and `tests/test_local_assets.py` are absent; `synthetic_track_load` was not run because its generate dependency failed. These missing test inputs are unrelated to the GUI changes.
- Forced asset regeneration preserved the exact baseline SHA-256 hashes:
  - `arena.tmnftrack`: `AC1C6C8567BB48ED49092D128EBE2813D7D9920A507A6E6BB93A3FE39415A903`
  - `car.tmnfvehicle`: `2CE36A6B444EE36DE1D316455E3E19304BD6880E329E767B6A4A30989B9ADB03`
  - `version.txt`: `5F77ACAF0AC4439FDF2324C4BF64AC4D334F156D8E1B5778F56D89C2BAD42434`
- Scripted native-window captures verified idle, acceleration, steering, and respawn behavior. Respawn snaps the camera back to the initial view.
- Captured performance with all details enabled was approximately **57–59 FPS**, with a final idle capture at **59 FPS**. Temporary draw-time instrumentation measured roughly 9–13 ms per draw and was removed from the final HUD.
