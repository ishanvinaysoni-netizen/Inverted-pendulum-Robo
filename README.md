<div align="center">

# ⚖️ Balance Lab 

### Can you keep a stick standing on a moving cart? Try it. Then watch the controller do it.

An inverted pendulum playground that runs in your browser, with a path to building the real robot.

![No install](https://img.shields.io/badge/install-none-brightgreen) ![Browser](https://img.shields.io/badge/runs%20in-any%20browser-blue) ![Python](https://img.shields.io/badge/python-3-yellow) ![Hardware](https://img.shields.io/badge/hardware%20plan-ESP32%20%2B%20NEMA17-orange)

<img src="docs/single.png" alt="Single pendulum balanced upright by the autonomous controller" width="900">

</div>

## Why we built it

Control theory is usually taught as equations on a slide. You only really *get* it after you've tried to balance the pole yourself, failed, and then watched an algorithm do it calmly. Balance Lab puts both side by side.

## 🚀 Try it in 10 seconds

Download the repo and double-click [`Cart-Pole/cartpole_web.html`](Cart-Pole/cartpole_web.html). That's it. One file, no install.

## ✨ What you can do

| | |
|---|---|
| 🎮 **Play it** | Push the cart with the arrow keys. Swing the pole up and hold it within ±10° for 1 second before the 60 s clock runs out. |
| 🤖 **Watch it solve it** | Energy-based swing-up from a dead hang, then a state-feedback balancer takes over and re-centres the cart. |
| 🤯 **Go double** | Two linked pendulums, one motor force, held upright by a 6-state LQR controller. |
| 🌬️ **Change the world** | Slide air density from vacuum to thick soup. Wheel friction is modelled too. Change the bob mass. |
| 📈 **See why** | Live force bar, cart-velocity graph and telemetry. |

<div align="center"><img src="docs/double.png" alt="Double inverted pendulum held upright with LQR" width="900"></div>

## 📊 Tested in simulation

| Test | Result |
|---|---|
| Swing-up and balance, vacuum (4 masses × 5 start angles) | **20 / 20** |
| Same, in real air (ρ = 1.225 kg/m³) | **20 / 20** |
| Same, in air about 8× denser (ρ = 10) | 16 / 20 |
| Double pendulum recovery, tilts up to 15° | **9 / 9**, settles in under 4 s |
| Python two-loop PID self-tests | **4 / 4** |

Reproduce them from the `Cart-Pole` folder:

```bash
pip install -r requirements.txt
python cartpole_sim.py --test   # PID self-tests
python _design_v2.py            # swing-up + balance sweep
python _double.py               # double pendulum LQR
python cartpole_sim.py          # play the Python version
```

## 🧠 How it works

```
 pole far from upright ──► SWING-UP: pump energy into the pole
                                │  within ~26° of vertical
                                ▼
                           BALANCE: feedback on position, speed, angle, spin
                                │
                                ▼
             force on cart (with drag + friction feed-forward)
```

Physics is integrated with a hand-written RK4 solver at 500 Hz in the browser.

## 🔧 Next: the real robot

The simulation is Phase 0. The hardware is planned and not yet built: **ESP32 + NEMA 17 stepper + AS5600 angle sensor + joystick**.

- [Build checklist](Cart-Pole/BUILD-CHECKLIST.md): parts list and step-by-step phases
- [Tuning notes](Cart-Pole/TUNING-NOTES.md): which gain to turn when it wobbles
- [Resources](Cart-Pole/RESOURCES.md): tutorials, papers and reference builds
- [Python simulator guide](Cart-Pole/README.md)

---

<div align="center">Built by students, with help from Claude. If you balance it on your first try, we don't believe you. 😄</div>
