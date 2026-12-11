"""
cartpole_sim.py -- Cart-Pole Inverted Pendulum Simulation (Phase 0)
====================================================================

This is your "simulate before you build" playground. It models the exact
machine you are going to build:

    * a CART that slides left/right on a rail, pushed by a force (your motor)
    * a ROD (pole) that pivots freely on top of the cart
    * a controller that keeps the rod upright by moving the cart
    * a "joystick" (keyboard arrows) that lets YOU nudge it -- the game

Two ways to run it
------------------
  1) Interactive game (opens a window):
        python cartpole_sim.py

  2) Automatic self-test (no window, checks the controller works):
        python cartpole_sim.py --test

Controls in the window
----------------------
  LEFT / RIGHT arrow .... move the target the cart tries to sit at (steer it)
  d ..................... kick the pole (a disturbance to fight)
  r ..................... reset
  [ / ] ................. make it EASIER / HARDER (less / more helpful PID)
  q ..................... quit

WHY two PID loops?
------------------
If you only correct the ANGLE, the cart happily balances the rod while
sliding off the end of the rail. So there are TWO cooperating loops:
    * ANGLE loop  -> keep the rod upright
    * POSITION loop -> gently pull the cart back to its target
The final motor force is: F = (angle loop) + (position loop)

Sign note: with the angle measured from upright (+ve = leaning toward +x)
and the physics in this file, BOTH loops add. The position loop is really
setting a tiny lean target -- when the cart is right of center it asks the
rod to lean a hair left, so the balancer then walks the cart back. If you
change the angle sign convention on your hardware, you may need to flip a
sign; the self-test below is how you'll catch that.

The gains at the top of this file are your tuning knobs. The values that
work HERE are your starting point on the real ESP32 hardware later.
"""

import argparse
import numpy as np


# ---------------------------------------------------------------------------
# 1. PHYSICAL PARAMETERS  (roughly match a real small desktop build)
# ---------------------------------------------------------------------------
class Params:
    M = 0.5        # cart mass (kg)
    m = 0.2        # pole mass (kg)
    L = 0.5        # full pole length (m)
    l = L / 2.0    # distance from pivot to pole's center of mass (m)
    g = 9.81       # gravity (m/s^2)
    b_cart = 0.10  # cart viscous friction (higher = stickier rail)
    b_pole = 0.002 # pivot friction (keep tiny -- a good bearing matters!)
    x_limit = 0.6  # rail goes from -0.6 m to +0.6 m (1.2 m total); past this = crash
    F_max = 20.0   # max force the motor can push (N)


# ---------------------------------------------------------------------------
# 2. CONTROLLER GAINS  (THE knobs you tune -- start here, then experiment)
# ---------------------------------------------------------------------------
class Gains:
    # --- ANGLE loop (keeps the rod up). Tune these FIRST. ---
    Kp_a = 30.0    # stiffness against falling
    Ki_a = 0.0     # removes slow lean; start at 0, add a little if it drifts
    Kd_a = 3.0     # damping -- stops the wobble growing

    # --- POSITION loop (pulls cart to target). Keep this GENTLE/slow. ---
    Kp_p = 2.0
    Kd_p = 4.0


# ---------------------------------------------------------------------------
# 3. DYNAMICS  (the physics -- you don't need to edit this)
# ---------------------------------------------------------------------------
# State vector s = [x, x_dot, theta, theta_dot]
#   x        : cart position (m), 0 = center
#   x_dot    : cart velocity (m/s)
#   theta    : rod angle from UPRIGHT (rad), 0 = straight up, +ve leans +x
#   theta_dot: rod angular velocity (rad/s)
def derivatives(s, F, p):
    x, x_dot, th, th_dot = s
    sin, cos = np.sin(th), np.cos(th)
    total = p.M + p.m

    temp = (F + p.m * p.l * th_dot ** 2 * sin) / total
    th_acc = (p.g * sin - cos * temp) / (p.l * (4.0 / 3.0 - p.m * cos ** 2 / total))
    x_acc = temp - p.m * p.l * th_acc * cos / total

    # simple friction (makes the sim behave more like the real world)
    x_acc -= p.b_cart * x_dot / total
    th_acc -= p.b_pole * th_dot

    return np.array([x_dot, x_acc, th_dot, th_acc])


def rk4_step(s, F, p, dt):
    """One Runge-Kutta 4 integration step -- accurate and stable."""
    k1 = derivatives(s, F, p)
    k2 = derivatives(s + 0.5 * dt * k1, F, p)
    k3 = derivatives(s + 0.5 * dt * k2, F, p)
    k4 = derivatives(s + dt * k3, F, p)
    return s + (dt / 6.0) * (k1 + 2 * k2 + 2 * k3 + k4)


# ---------------------------------------------------------------------------
# 4. THE CONTROLLER  (two cooperating PID loops)
# ---------------------------------------------------------------------------
class TwoPID:
    def __init__(self, gains, dt):
        self.g = gains
        self.dt = dt
        self.integ = 0.0        # accumulated angle error (for the Ki term)
        self.assist = 1.0       # 1.0 = full help; lower = harder game

    def reset(self):
        self.integ = 0.0

    def compute(self, s, target_x):
        x, x_dot, th, th_dot = s

        # ANGLE loop: theta_dot is measured directly, so we use it as the
        # D term (cleaner than differentiating a noisy angle -- remember this
        # trick for the hardware, where you'll low-pass filter theta_dot).
        self.integ += th * self.dt
        u_angle = self.g.Kp_a * th + self.g.Ki_a * self.integ + self.g.Kd_a * th_dot

        # POSITION loop: gently chase the target the joystick sets. Tuned
        # softly, this nudges the balance point so the cart drifts back to
        # the target instead of sliding off the rail.
        u_pos = self.g.Kp_p * (x - target_x) + self.g.Kd_p * x_dot

        # Combine (the two terms ADD -- see the sign note in the docstring).
        # `assist` scales the balancer's authority for the game: less
        # authority -> the human has to do more -> harder but doable.
        F = self.assist * (u_angle + u_pos)
        return float(np.clip(F, -Params.F_max, Params.F_max))


# ---------------------------------------------------------------------------
# 5A. HEADLESS SELF-TEST  (no window -- proves the controller works)
# ---------------------------------------------------------------------------
def run_headless():
    p, dt = Params(), 0.005          # 200 Hz control loop
    ok = True

    def simulate(s0, target_x, seconds, disturb_at=None):
        ctrl = TwoPID(Gains(), dt)
        s = np.array(s0, dtype=float)
        max_angle, steps = 0.0, int(seconds / dt)
        for k in range(steps):
            F = ctrl.compute(s, target_x)
            if disturb_at is not None and abs(k * dt - disturb_at) < dt:
                s[3] += 1.0          # a light "tap" on the pole (rad/s)
            s = rk4_step(s, F, p, dt)
            if k * dt > 1.0:         # ignore the first second (settling)
                max_angle = max(max_angle, abs(s[2]))
            if abs(s[2]) > 0.7 or abs(s[0]) > p.x_limit:
                return None, s        # fell over / hit the rail end
        return max_angle, s

    print("Running self-tests (gains: Kp_a=%.1f Kd_a=%.1f Kp_p=%.1f Kd_p=%.1f)\n"
          % (Gains.Kp_a, Gains.Kd_a, Gains.Kp_p, Gains.Kd_p))

    tests = [
        ("Catch a leaning rod (8.6 deg)", [0, 0, 0.15, 0], 0.0, 8, None),
        ("Recenter cart from 30 cm off",  [0.3, 0, 0.0, 0], 0.0, 10, None),
        ("Survive a mid-run tap",         [0, 0, 0.05, 0], 0.0, 10, 3.0),
        ("Follow joystick target +25 cm", [0, 0, 0.0, 0], 0.25, 10, None),
    ]
    for name, s0, tgt, secs, dist in tests:
        max_angle, s = simulate(s0, tgt, secs, dist)
        if max_angle is None:
            print("  [FAIL] %-32s -> fell over" % name)
            ok = False
        else:
            print("  [PASS] %-32s -> peak angle %.2f deg, cart at %.3f m"
                  % (name, np.degrees(max_angle), s[0]))
    print("\n%s" % ("ALL TESTS PASSED -- the controller balances."
                     if ok else "SOME TESTS FAILED -- adjust the gains above."))
    return ok


# ---------------------------------------------------------------------------
# 5B. INTERACTIVE GAME  (opens a window; arrows = your joystick)
# ---------------------------------------------------------------------------
def run_animation():
    import matplotlib.pyplot as plt
    import matplotlib.animation as animation

    p, dt = Params(), 0.005
    ctrl = TwoPID(Gains(), dt)

    state = {"s": np.array([0, 0, 0.10, 0], dtype=float), "target": 0.0, "F": 0.0}

    def reset():
        state["s"] = np.array([0, 0, 0.10, 0], dtype=float)
        state["target"] = 0.0
        ctrl.reset()

    fig, ax = plt.subplots(figsize=(9, 4))
    ax.set_xlim(-0.75, 0.75)
    ax.set_ylim(-0.2, 0.75)
    ax.set_aspect("equal")
    ax.axhline(0, color="#888", lw=1)
    ax.plot([-p.x_limit, -p.x_limit], [-0.05, 0.05], color="r", lw=2)
    ax.plot([p.x_limit, p.x_limit], [-0.05, 0.05], color="r", lw=2)
    cart = plt.Rectangle((-0.06, -0.03), 0.12, 0.06, fc="#2b6cb0")
    ax.add_patch(cart)
    (rod,) = ax.plot([], [], color="#e53e3e", lw=4)
    (bob,) = ax.plot([], [], "o", color="#c53030", ms=10)
    (tgt,) = ax.plot([], [], "^", color="#38a169", ms=10)
    txt = ax.text(-0.72, 0.66, "", fontsize=9, family="monospace")

    def on_key(e):
        if e.key == "left":
            state["target"] = max(-p.x_limit, state["target"] - 0.05)
        elif e.key == "right":
            state["target"] = min(p.x_limit, state["target"] + 0.05)
        elif e.key == "d":
            state["s"][3] += 1.2            # tap the pole (disturbance)
        elif e.key == "r":
            reset()
        elif e.key == "]":
            ctrl.assist = min(1.0, ctrl.assist + 0.1)   # more help = easier
        elif e.key == "[":
            ctrl.assist = max(0.2, ctrl.assist - 0.1)   # less help = harder
        elif e.key == "q":
            plt.close(fig)

    fig.canvas.mpl_connect("key_press_event", on_key)

    def update(_):
        # run several physics steps per drawn frame so it feels real-time
        for _ in range(4):
            state["F"] = ctrl.compute(state["s"], state["target"])
            state["s"] = rk4_step(state["s"], state["F"], p, dt)
            if abs(state["s"][0]) > p.x_limit:     # hit the rail end -> reset
                reset()
        x, _, th, _ = state["s"]
        top = (x + p.L * np.sin(th), p.L * np.cos(th))
        cart.set_xy((x - 0.06, -0.03))
        rod.set_data([x, top[0]], [0, top[1]])
        bob.set_data([top[0]], [top[1]])
        tgt.set_data([state["target"]], [-0.12])
        txt.set_text("angle %+6.1f deg   cart %+.2f m   target %+.2f m\n"
                     "force %+6.1f N     assist %.0f%%  (arrows steer, d kick, "
                     "[ ] harder/easier, r reset)"
                     % (np.degrees(th), x, state["target"], state["F"],
                        ctrl.assist * 100))
        return cart, rod, bob, tgt, txt

    ani = animation.FuncAnimation(fig, update, interval=20, blit=False,
                                  cache_frame_data=False)
    plt.title("Cart-Pole -- balance the rod, steer with the arrow keys")
    plt.tight_layout()
    plt.show()
    return ani


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description="Cart-pole inverted pendulum sim")
    ap.add_argument("--test", action="store_true",
                    help="run the headless self-test instead of the window")
    args = ap.parse_args()
    if args.test:
        run_headless()
    else:
        run_animation()
