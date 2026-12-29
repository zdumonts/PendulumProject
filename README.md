# Inverted Pendulum

A small Python simulation of a cart on a track with a pendulum on top.
The default window models the selected real parts in [HARDWARE.md](HARDWARE.md).
A controller moves the cart left and right to keep the pendulum upright.

![Inverted Pendulum window](preview.png)

## What it does

- The default simulation uses the parts and specs in `cart_pole/hardware.py`:
  a BulkMan 1000 mm V-Slot belt actuator kit with a NEMA 17 motor and 30T GT2
  pulley, a 400 mm carbon rod with a steel tip weight, an AS5600 angle sensor,
  an ESP32, and a TMC2209 driver.
- The model uses estimated masses of 247 g for the moving cart and 35.8 g for
  the pendulum (rod plus tip weight). The rod has mass along its length, not
  just a weight at the tip. Its center of mass is about 321 mm from the pivot.
- The actuator limits come from the kit: 11 N maximum force, 0.167 m/s top
  speed, and a soft track limit of plus or minus 0.30 m from the center. The
  soft limit is the firmware stop before the rail end. The 30T pulley at
  1/8 microstep needs 26.67 step pulses per mm, or about 4.4 kHz at top speed.
- Physics advances every 1 ms. The controller runs every 5 ms (200 Hz), like the
  planned ESP32 loop, and sees the angle rounded to the AS5600 12-bit step of
  0.088 degrees.
- The controller uses LQR (linear-quadratic regulator) to choose the cart force.
  It holds the rod upright and brings the cart back to the center of the track.
- The live window uses Tkinter, Python's built-in window toolkit. It shows the
  full 1000 mm rail, the soft limits, the cart, the rod, and live values for
  tilt, cart position, speed, and force.
- Click **Reset** or press **R** for a new run with a small random tilt.
  A run ends if the pendulum falls past 60 degrees or the cart hits the soft
  limit.
- Cart position and speed are assumed to come from stepper step counts after
  homing, with no missed steps. The model assumes the kit can supply its full
  11 N up to the rated 0.167 m/s top speed. It does not include friction, belt
  stretch, sensor noise, or the drop in motor force at high speed.

## Install

The project uses only the Python standard library. It needs no pip packages
and no virtual environment. You need Python 3.10 or newer with Tkinter.

Check Tkinter with `python3 -m tkinter`. If a small window opens, you are ready.

If Tkinter is missing:

- **python.org installer:** Tkinter is included.
- **Mac with Homebrew Python:** install the Tk package that matches `python3 --version`.
  For Python 3.15, run `brew install python-tk@3.15`.
- **Ubuntu or Debian:** run `sudo apt install python3-tk`.

## Run

```bash
python3 -m cart_pole
```

Close the window or press **Esc** to stop.

## Real hardware

[HARDWARE.md](HARDWARE.md) is the parts list for the selected build.
`cart_pole/hardware.py` holds their specs and builds the default simulation.
The ESP32 firmware is not written yet.

## Files

- `cart_pole/hardware.py` — the selected parts, their specs, and the simulation built from them.
- `cart_pole/physics.py` — the equations of motion for a point mass or a rigid pendulum.
- `cart_pole/controller.py` — the balancing controller.
- `cart_pole/simulation.py` — steps the physics and controller, and applies the actuator and sensor limits.
- `cart_pole/window.py` — the live Tkinter window and Reset button.
- `HARDWARE.md` — the parts list.

To change the parts or specs, edit `cart_pole/hardware.py`.
`CartPolePhysics()` and `Simulation()` still work as a generic cart-pole with
the original point-mass model.
