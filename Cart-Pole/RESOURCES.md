# Resources -- Cart-Pole Inverted Pendulum

Curated and checked. Start with the "Learn the theory" section alongside
your Phase 0 sim work, then use the "Reference builds" when you start
buying and wiring hardware.

## Learn the theory (do these with the sim)

- **U. Michigan CTMS -- Inverted Pendulum** (the single best free tutorial):
  - System Modeling: https://ctms.engin.umich.edu/CTMS/index.php?example=InvertedPendulum&section=SystemModeling
  - PID Controller Design: https://ctms.engin.umich.edu/CTMS/index.php?example=InvertedPendulum&section=ControlPID
  - State-Space / LQR Design: https://ctms.engin.umich.edu/CTMS/index.php?example=InvertedPendulum&section=ControlStateSpace
- **Steve Brunton -- Inverted Pendulum on a Cart (Control Bootcamp):**
  https://www.youtube.com/watch?v=qjhAAQexzLg  (whole series teaches LQR well)
- **Interactive browser sim (no install):**
  https://wokwi.com/projects/388196613643389953
- **Gymnasium `CartPole-v1`** -- the standard software version of this exact system.

## Reference builds to copy from (real, working)

- **Ian Carey -- Inverted Pendulum** (stepper + optical encoder + Arduino Mega +
  DRV8825; closest to your intended build):
  https://iancarey.ie/projects/invertedpendulum
- **Arduino Project Hub -- Inverted Pendulum on a Cart (zjor):**
  https://projecthub.arduino.cc/zjor/inverted-pendulum-on-a-cart-d4fdfc
- **Open-Source Inverted Pendulum -- Hackaday.io** (uses the AS5600 encoder like us):
  https://hackaday.io/project/167290-open-source-inverted-pendulum/details
- **Inverted pendulum on a cart -- Hackaday.io** (full build log):
  https://hackaday.io/project/181812-inverted-pendulum-on-a-cart
- **github.com/boubkerbellahna/Arduino-Inverted-Pendulum-Robot** (Arduino Uno code):
  https://github.com/boubkerbellahna/Arduino-Inverted-Pendulum-Robot
- **github.com/SensorsINI/physical-cartpole** (more advanced HW + control):
  https://github.com/SensorsINI/physical-cartpole
- **github.com/hgducharme/inverted-pendulum** (control-theory-focused project):
  https://github.com/hgducharme/inverted-pendulum
- **STM32 Inverted Pendulum -- YouTube playlist** (design + control series):
  https://www.youtube.com/playlist?list=PLmXXQ1iFwiyLxOdnT1Z9XPEB38ek-HJ8C

## Advanced: automatic swing-up

- **Astrom & Furuta -- "Swinging up a Pendulum by Energy Control"** (the classic paper, free PDF):
  https://coecsl.ece.illinois.edu/ge420/ast_fur96.pdf

## Firmware libraries you'll likely use (ESP32 + NEMA 17)

- `FastAccelStepper` -- hardware-timed stepping on ESP32 (smooth, non-blocking)
- `AS5600` Arduino library -- read the magnetic angle sensor over I2C
- (background) `AccelStepper` -- simpler stepper control, good for the test sketches

## Note on "PID vs LQR"

Your sim uses two PID loops because that's the friendliest on-ramp and it
works. The "textbook best" method is LQR (one set of 4 gains tuned together
for the 4 states: cart position, cart velocity, angle, angle rate). The CTMS
State-Space page walks through it. Do PID first; graduate to LQR in Phase 6.
