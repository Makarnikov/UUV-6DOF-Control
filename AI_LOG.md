# AI usage log

## 2026-12-22 – Rotation checks and repository setup

This entry summarizes the initial learning sessions retrospectively.

- The developer requested a step-by-step derivation of the BODY-to-NED transformation and a review of the Python implementation.
- The developer implemented the rotation functions and corrected the multiplication order and degree-to-radian conversion after reviewing examples with the assistant.
- The assistant added the combined rotation assertion using the basis-vector mapping derived during the discussion. Forward maps to east, right to down and down to north.
- The assistant ran all six checks. Reversing the multiplication order in a temporary copy caused only the combined check to fail.
- The assistant drafted the README and this log. The developer can reproduce the checks using the README commands.
