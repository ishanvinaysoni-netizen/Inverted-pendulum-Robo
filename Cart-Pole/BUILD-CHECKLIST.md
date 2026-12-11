# Cart-Pole Build Checklist & Tracker

Tick boxes as you go. Don't skip Phase 0 -- it saves you weeks.
Target hardware: **ESP32** + **NEMA 17 stepper** + **AS5600** angle sensor.

---

## Phase 0 -- Simulate first (1-2 weeks, $0)

- [ ] `pip install -r requirements.txt`
- [ ] Run `python cartpole_sim.py --test` -> all four tests PASS
- [ ] Run `python cartpole_sim.py` and balance/steer it by hand
- [ ] Read CTMS: System Modeling (see RESOURCES.md)
- [ ] Read CTMS: PID Controller Design
- [ ] Watch Steve Brunton -- Inverted Pendulum (Control Bootcamp)
- [ ] Deliberately break it: set `Kd_a = 0` -> watch it oscillate. Understand why.
- [ ] Change rod length `L` in the sim -> confirm a LONGER rod is EASIER
- [ ] Log at least 3 gain experiments in `TUNING-NOTES.md`
- [ ] (Stretch) Read CTMS: State-Space / LQR -- the "proper" method

**Exit criteria:** you can explain what each of Kp_a, Kd_a, Kp_p, Kd_p does,
and the sim holds the rod up while recentering the cart.

---

## Phase 1 -- Buy hardware

Mechanical
- [ ] ~1.2 m of 2020 V-slot aluminum extrusion (the rail)
- [ ] V-slot wheeled gantry plate (the cart)  *(or 8 mm rods + LM8UU bearings)*
- [ ] GT2 timing belt + 20-tooth drive pulley + idler pulley
- [ ] Light rod, 30-50 cm (aluminum/carbon), optional small tip weight
- [ ] ONE good low-friction ball bearing for the pivot  <-- most important part
- [ ] 2x mechanical limit switches (rail ends)
- [ ] Motor mount + end brackets + fasteners

Electronics
- [ ] ESP32 dev board
- [ ] NEMA 17 stepper motor
- [ ] TMC2209 stepper driver  *(or DRV8825)*
- [ ] AS5600 magnetic encoder board + a diametric magnet
- [ ] 2-axis analog thumb-joystick module
- [ ] 12 V (or 24 V) 5 A power supply
- [ ] Big red E-STOP / power switch  <-- this thing whips around
- [ ] Perfboard/breadboard, Dupont/JST wires, connectors

---

## Phase 2 -- Build mechanics (no electronics yet)

- [ ] Rail assembled, motor + belt mounted, cart slides end-to-end BY HAND
- [ ] Cart coasts freely (fix any stiffness NOW)
- [ ] Pivot bearing mounted on cart; rod swings for several seconds when dropped
- [ ] AS5600 chip sits 1-2 mm above the diametric magnet, centered
- [ ] Both limit switches mounted at the rail ends

---

## Phase 3 -- Electronics + verify each sensor separately

- [ ] Wire ESP32 power + ground rails; E-stop cuts motor power
- [ ] AS5600 test sketch: angle prints cleanly 0-360 deg, no jumps
- [ ] Define "upright" = 0 in firmware
- [ ] Stepper test: cart moves a fixed distance both directions
- [ ] Homing routine: drive to a limit switch, set reference, move to center = 0
- [ ] Compute distance-per-step (belt pitch x pulley teeth / steps-per-rev)
- [ ] Joystick test: X axis maps to -1..+1, centered
- [ ] Safety: tripping a limit switch during run cuts the motor immediately

---

## Phase 4 -- Balance controller on hardware

- [ ] Control loop runs at fixed rate (aim 200-500 Hz); print loop timing
- [ ] Read angle + compute angle_rate; LOW-PASS FILTER the rate (kills jitter)
- [ ] Port the two-PID controller from the sim; start with the SIM gains
- [ ] Map controller output -> stepper (output = target cart VELOCITY for a stepper)
- [ ] "Balance from upright": hold rod up by hand, controller catches & holds it
- [ ] Retune on hardware: Kp_a -> Kd_a -> (small) Ki_a -> then position loop
- [ ] It holds the rod upright for 30+ seconds unaided

**This is ~80% of the whole achievement. Celebrate here.**

---

## Phase 5 -- Joystick game

- [ ] Joystick X sets the cart target (steer the balance)
- [ ] Add a difficulty scale (the `assist` idea from the sim)
- [ ] Tune so a skilled hand keeps it up but a lazy one drops it
- [ ] (Optional) route part of the joystick straight to the motor as a disturbance

---

## Phase 6 -- Advanced (optional)

- [ ] Energy-based SWING-UP (Astrom & Furuta paper) then hand off to the balancer
- [ ] Replace the two PIDs with a proper LQR (4-state feedback)
- [ ] Telemetry over ESP32 WiFi to plot angle/position live while tuning

---

## Running log

_Date -- what I did -- what worked / what broke -- next step_

- 2026-07-23 -- Set up Phase 0 sim, all self-tests pass -- next: work CTMS + tune gains
