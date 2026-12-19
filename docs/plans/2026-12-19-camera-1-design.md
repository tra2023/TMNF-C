# Trackmania 2020 Camera 1 Design

Date: 2026-12-19  
Status: Implemented

## Understanding Summary

- Improve the existing synthetic Win32 GUI chase camera so it behaves like the normal Camera 1 in Trackmania 2020.
- Follow the car's horizontal momentum rather than rigidly following the direction in which the car's nose points.
- Provide a higher, farther, smooth, upright view that remains readable during drifts.
- Preserve wall obstruction handling and immediate camera reset after respawn.
- Leave vehicle physics, driving controls, track rendering, and the HUD unchanged.
- Retain the existing 60 FPS render target at 960×600 with lightweight, allocation-free camera math.

## Assumptions

- “Camera 1” means the normal external Camera 1, not its closer alternate view.
- Exact Trackmania distance, height, FOV, and smoothing constants are unavailable; initial values will be tuned conservatively by feel rather than described as exact measurements.
- The application remains local-only, with no new network, account, telemetry, privacy, or security-sensitive behavior.
- Maintenance stays within the current small C codebase and existing Win32/software-rendering architecture.
- One local player and one world/vehicle remain the only supported scale.

## Explicit Non-Goals

- Camera 2, Camera 3, free camera, alternate Camera 1, mouse orbit, and look-behind controls.
- A fully simulated 3D spring camera or vertical-velocity-driven camera yaw.
- Changes to physics, vehicle handling, input mapping, asset generation, or deterministic simulation.
- A general-purpose camera framework or new third-party dependency.

## Decision Log

| Decision | Alternatives considered | Rationale |
| --- | --- | --- |
| Implement normal Camera 1 only | Include alternate Camera 1; add several camera modes | Matches the confirmed scope and avoids unnecessary controls and state. |
| Use a yaw-based momentum camera | Minimal velocity substitution with existing eye/target smoothing; fully spring-driven 3D camera | Gives stable drift framing and consistent eye/target alignment with moderate complexity and lower tuning risk. |
| Smooth yaw and car anchor separately | Continue independently smoothing eye and look target | Prevents camera position and viewing direction from disagreeing during sharp motion. |
| Use shortest-path angular interpolation | Interpolate direction vectors or raw angles directly | Avoids long-way rotation and discontinuities at ±180°. |
| Fall back to car heading at very low speed | Always use velocity direction | Avoids unstable yaw when velocity is near zero. |
| Hold current yaw while reversing | Immediately align to reverse velocity | Prevents a disruptive 180° camera swing. |
| Ignore vertical velocity for yaw | Full 3D velocity alignment | Keeps the normal camera upright and avoids jump-induced pitch/yaw instability. |
| Retain obstruction raycast and reset snapping | Remove them for simpler code | Preserves established wall safety and respawn behavior. |
| Pull in immediately but release obstruction smoothly | Reconstruct the full boom as soon as the ray clears | Prevents wall clipping without an outward snap; persistent boom scale keeps the release frame-rate independent. |
| Exclude invalid positions and timestamps from persistent history | Blend or store non-finite samples | Prevents permanent NaN contamination and allows recovery on the next valid sample. |
| Reseed yaw on every initialization/teleport, including reverse | Apply reverse yaw holding to the old pre-teleport state | Ensures a discontinuity is initialized from the new car state rather than stale history. |
| Keep physics and rendering stack unchanged | Refactor shared engine code or replace renderer | Limits regression risk and maintains the 60 FPS software-rendering target. |

## Final Design

### 1. Camera State and Data Flow

`make_camera` in `gui/render.c` will own persistent state for smoothed camera yaw, smoothed car anchor position, initialization, and previous frame time.

Each rendered frame will:

1. Read car position, heading, and horizontal velocity from the existing world state.
2. Select a desired yaw from momentum, with low-speed and reverse handling.
3. Rotate current yaw toward the desired yaw along the shortest angular path using frame-rate-independent smoothing.
4. Smooth the car anchor and derive the eye behind/above it from the smoothed yaw.
5. Derive a look target ahead of the car along the same yaw.
6. Apply the existing track raycast to pull the eye inward when obstructed.
7. Build the upright view basis and projection using the existing projection code.

Initial tuning will start around 8–9 metres behind and 4 metres above the car, with moderate look-ahead. Existing FOV remains unchanged initially. No per-frame allocations are required.

### 2. Behavior and Edge Cases

- **Normal driving:** Camera yaw follows horizontal velocity.
- **Drifting/sliding:** The view follows travel momentum instead of snapping to the car's nose.
- **Sharp turns:** Shortest-arc interpolation prevents accidental full rotations.
- **Stopped/very slow:** Camera yaw gently returns to car heading.
- **Reversing:** Current yaw is held rather than immediately swinging 180°.
- **Jumps:** Vertical velocity does not affect yaw; anchor height is smoothed and the camera stays upright.
- **Respawn/large teleport:** Camera state snaps immediately.
- **Walls:** Existing camera boom raycast and near-plane safeguards remain in force.
- **Invalid frame time:** Existing fallback and delta-time clamping remain in force.

### 3. Error Handling and Maintenance

- Degenerate horizontal velocity or rotation data must use safe heading/yaw fallbacks.
- Non-finite or non-positive frame deltas must not contaminate persistent camera state.
- Angle wrapping must keep stored yaw bounded and finite.
- Camera changes remain localized to `gui/render.c` and its existing self-test path; public physics APIs do not change.
- No new runtime dependency, asset, configuration format, or background work is introduced.

## Verification Strategy

1. Run the existing physics and renderer self-tests before and after implementation; physics output must remain unchanged.
2. Add focused checks for shortest-path yaw interpolation across ±180°, low-speed heading fallback, reverse yaw holding, finite/bounded state, and reset snapping where practical.
3. Retain and run existing close-wall and look-ahead obstruction regressions.
4. Build with the existing CMake/Windows toolchain and address new warnings.
5. Manually verify idle, acceleration, steering, sustained drift, stopping, reversing, jumping, wall contact, and respawn.
6. Confirm the 960×600 render loop remains near its existing 60 FPS target; reduce tuning complexity rather than changing physics or rendering architecture if profiling regresses.

## Risks

- **Momentum tuning feels too loose or too rigid:** Smoothing and speed thresholds require visual tuning; starting values are not exact TM2020 measurements.
- **Low-speed/reverse transitions can still feel unnatural:** Explicit fallback rules and focused tests reduce popping, but manual driving validation remains necessary.
- **Angle wrapping bugs:** Shortest-arc helper tests across the ±180° boundary mitigate this risk.
- **Wall pull-in can override smoothed positioning:** Existing obstruction behavior is retained and may still produce a necessary abrupt pull-in near geometry.
- **Software-renderer performance:** Added trigonometry is small but will be checked against the existing frame-rate baseline.
- **Accidental simulation changes:** The implementation must not modify world state or physics code; before/after self-test output provides a regression check.

## Implementation Notes

- `gui/render.c` now stores a smoothed car anchor and bounded camera yaw instead of independently smoothed eye/target positions.
- Horizontal velocity selects the desired yaw above the low-speed threshold. Shortest-arc interpolation handles the ±180° boundary, while reverse motion holds the current yaw.
- The initial chase tuning uses an 8.5–9.5 m speed-dependent boom, 4.2 m height, and 4–6 m speed-dependent look-ahead. Yaw and anchor response rates are 4 and 10 per second respectively.
- Existing wall obstruction, near-plane, upright view, reset, and large-teleport behavior remain in place. Obstruction pull-in is immediate, while a persistent boom scale releases smoothly after the ray clears.
- Invalid positions reuse the last finite anchor or await the first valid sample; invalid timestamps are excluded from frame-delta history. Teleports reseed yaw even when the new sample is reversing.
- Renderer self-tests cover angle-boundary interpolation, stopped/moving/reverse yaw selection, finite bounded angles, and reset state in addition to the previous clipping and obstruction checks.
- State-level tests drive `update_camera` through initialization, reverse teleport, NaN-then-valid recovery, first-valid-sample reseeding, and invalid-timestamp recovery. A hit-to-clear raycast sequence verifies persistent obstruction release.

## Verification Results

- Release build completed successfully with no new compiler warnings.
- Existing physics self-test: **PASS**, 2,050 ticks, with output identical to the pre-change baseline.
- Renderer self-test: **PASS**, including the new camera regressions and existing obstruction checks.
- `physics_smoke`, `vehicle_compute_smoke`, and `gate_observation`: **PASS**.
- DPI-correct native-window captures verified idle, acceleration, steering, respawn, reverse, and braking transitions. The car remained framed and reset restored the idle view.
- Captured rendering performance was approximately **58–59 FPS**. A separate capture near the rear boundary wall confirmed the expected obstruction pull-in rather than a smoothing failure.
- Exact Trackmania feel remains subject to interactive tuning; the implemented constants are conservative starting values, not measured game values.
