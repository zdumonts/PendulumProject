# Inverted Pendulum

A small Python simulation of a cart on a track with a pendulum on top.
A controller moves the cart left and right to keep the pendulum upright.

![Inverted Pendulum window](preview.png)

## What it does

- The physics uses gravity, cart mass, pendulum mass and rod length.
  The rod is massless and the pendulum mass is a point mass at the rod end.
- The controller uses LQR (linear-quadratic regulator) to choose the cart force.
  It holds the rod upright and brings the cart back to the center of the track.
- The live window uses Tkinter, Python's built-in window toolkit.
  It shows the cart and rod moving, plus the tilt, cart position and force.
- Click **Reset** or press **R** for a new run with a small random tilt.
  A run ends if the pendulum falls past 60 degrees or the cart leaves the track.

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

## Files

- `cart_pole/physics.py` — the equations of motion.
- `cart_pole/controller.py` — the balancing controller.
- `cart_pole/simulation.py` — steps the physics and controller, and checks the track limits.
- `cart_pole/window.py` — the live Tkinter window and Reset button.

To change the model, edit the defaults in `CartPolePhysics` in `physics.py`.
To change the track length or starting tilt, edit `simulation.py`.
To change the force limit, edit `controller.py`.
