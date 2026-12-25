# AI usage log

## 2026-12-22 – Rotation checks and repository setup

This entry summarizes the initial learning sessions retrospectively.

- The developer requested a step-by-step derivation of the BODY-to-NED transformation and a review of the Python implementation.
- The developer implemented the rotation functions and corrected the multiplication order and degree-to-radian conversion after reviewing examples with the assistant.
- The assistant added the combined rotation assertion using the basis-vector mapping derived during the discussion. Forward maps to east, right to down and down to north.
- The assistant ran all six checks. Reversing the multiplication order in a temporary copy caused only the combined check to fail.
- The assistant drafted the README and this log. The developer can reproduce the checks using the README commands.

## 2026-12-22 – Rotation properties

The developer asked how validation relates to vehicle control. The assistant added four checks for a mixed orientation and verified that all ten assertions passed. The example uses an assumed BODY velocity of [2, 1, -0.5] m/s.

## 2026-12-23 – Test separation

The assistant moved the ten checks into unittest, updated the run command and verified all ten by direct execution and discovery. The rotation formulas stayed unchanged.

The assistant added a fixed NED frame plot and checked the projected directions using Matplotlib Agg.

The developer implemented BODY arrows. The assistant added Matplotlib sliders and verified five orientations with Agg and TkAgg.

The assistant added illustrative UUV geometry and verified yaw direction and rigid rotation. All twelve tests passed. Five slider settings were checked with Agg.

## 2026-12-25 — Thruster geometry

The assistant derived a simulation-only point-force matrix and compared all eight positions and thrust directions with the PX4 Classic SDF. All 15 tests passed. Heavy-specific hydrodynamics remain unverified.

The assistant implemented nominal pseudoinverse allocation and documented the bounded QP. Analytical surge, mixed wrench, null-space and rejection checks passed.

The assistant created a Gazebo allocation demo, corrected force sample timing and restored GUI rendering by adding GzSceneManager. Verified the GUI and the 16 s pose trace.
