# Inverted Pendulum

A small Python simulation of a cart on a track with a pendulum on top.
A controller moves the cart left and right to keep the pendulum upright.

![Inverted Pendulum window](preview.png)

## What it does

- The physics uses gravity, cart mass, pendulum mass and rod length.
  The rod is massless and the pendulum mass is a point mass at the rod end.
- The controller uses LQR (linear-quadratic regulator) to choose the cart force.
  It holds the rod upright and brings the cart back to the center of the track.
- The live window shows the cart and rod moving. It also shows the tilt,
  cart position and force.
- Click **Reset** or press **R** for a new run with a small random tilt.
  A run ends if the pendulum falls past 60 degrees or the cart leaves the track.

## Install

You need Python 3.10 or newer.

```bash
python3 -m venv .venv
source .venv/bin/activate        # Windows: .venv\Scripts\activate
pip install -r requirements.txt
```

## Run

```bash
python -m cart_pole
```

Close the window or press **Esc** to stop.

## Files

- `cart_pole/physics.py` — the equations of motion.
- `cart_pole/controller.py` — the balancing controller.
- `cart_pole/simulation.py` — steps the physics and controller, and checks the track limits.
- `cart_pole/window.py` — the live window and Reset button.

To change the model, edit the defaults in `CartPolePhysics` in `physics.py`.
To change the track length or starting tilt, edit `simulation.py`.
To change the force limit, edit `controller.py`.
