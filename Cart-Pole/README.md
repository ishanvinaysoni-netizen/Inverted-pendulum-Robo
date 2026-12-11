# Cart-Pole Inverted Pendulum Robot

Build a machine that balances one rod on a motor-driven cart, and add a
joystick so a human can steer it while the controller keeps it upright.
This is the classic **cart-pole inverted pendulum** control problem.

Target hardware (chosen): **ESP32** brain + **NEMA 17 stepper** motor.

## Folder contents

| File | What it is |
|------|-----------|
| `cartpole_sim.py`  | Phase 0 simulation. Tune the controller here BEFORE building. |
| `BUILD-CHECKLIST.md` | The full step-by-step build plan, with checkboxes. |
| `RESOURCES.md`     | Every reference build, paper, and video, organized. |
| `TUNING-NOTES.md`  | A log to record gain experiments (sim and hardware). |
| `requirements.txt` | Python deps (`numpy`, `matplotlib`). |

## Quick start (do this today)

```powershell
# from this folder:
python -m pip install -r requirements.txt

# 1) prove the controller works (no window, ~1 second):
python cartpole_sim.py --test

# 2) play the game (opens a window):
python cartpole_sim.py
```

In the game window:

| Key | Action |
|-----|--------|
| LEFT / RIGHT | steer: move the target the cart sits at |
| `d` | tap the pole (a disturbance to fight) |
| `[` / `]` | make it HARDER / EASIER (less / more PID help) |
| `r` | reset |
| `q` | quit |

## The idea in one paragraph

A single PID on the rod angle keeps the rod up but lets the cart slide off
the rail. So the controller uses **two cooperating loops**: an ANGLE loop
(keep the rod upright) and a POSITION loop (pull the cart back to a target).
The joystick sets that target, so you "steer" the balance. Turning down the
balancer's authority (the `assist` value) makes the game harder but still
doable. Every gain you tune in the sim becomes your starting point on the
real ESP32 firmware.

## Your recommended path

1. **Phase 0 (now):** tune the sim. Read `RESOURCES.md` -> the U. Michigan
   CTMS tutorial in parallel so you understand *why* the gains do what they do.
2. **Phases 1-3:** buy parts, build the mechanics, verify each sensor.
3. **Phase 4:** get "balance from upright" working on hardware.
4. **Phase 5:** wire the joystick, tune difficulty.
5. **Phase 6 (optional):** automatic swing-up + upgrade to LQR.

See `BUILD-CHECKLIST.md` for the detailed steps.
