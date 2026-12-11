# Tuning Notes

Log every gain experiment here -- in the sim first, then on hardware. The
goal is to build intuition, not just find one magic set of numbers.

## How to tune (order matters)

1. **Kp_a** (angle stiffness): raise until the rod is caught but starts to buzz/oscillate.
2. **Kd_a** (angle damping): raise until the oscillation is smooth and settles.
3. **Ki_a** (angle integral): add a SMALL amount only if the rod settles at a constant lean.
4. **Kp_p / Kd_p** (position loop): raise gently until the cart returns to center
   without fighting the balance. Too high -> the cart hunts and the rod falls.

Symptoms -> cause:
- rod oscillation grows -> Kp_a too high or Kd_a too low
- cart slowly slides off -> position loop too weak (raise Kp_p a little)
- violent jitter (hardware) -> noisy angle-rate; filter it, and/or loop too slow
- cart hunts back and forth -> position loop too aggressive (lower Kp_p/Kd_p)

## Known-good baseline (from the sim self-test, all 4 tests pass)

| Kp_a | Ki_a | Kd_a | Kp_p | Kd_p | Notes |
|------|------|------|------|------|-------|
| 30.0 | 0.0  | 3.0  | 2.0  | 4.0  | pole ~11 rad/s, damping ~0.7; recenters cart |

## My experiments

| Date | Where | Kp_a | Ki_a | Kd_a | Kp_p | Kd_p | Result / observation |
|------|-------|------|------|------|------|------|----------------------|
|      | sim   |      |      |      |      |      |                      |
|      | sim   |      |      |      |      |      |                      |
|      | hw    |      |      |      |      |      |                      |
