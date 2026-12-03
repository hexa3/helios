# Helios

a 6-DOF robot arm simulator in pure Python: forward kinematics, inverse kinematics, gravity torques, impedance control and a fake torque sensor, all wired into one live matplotlib dashboard

**[writeup](https://sheheryar.xyz/helios/)** · [the code (one file)](main.py) · [all my projects](https://sheheryar.xyz/projects)

<img src="docs/dashboard-home.png" width="900" alt="The Helios dashboard: a 3D plot of the arm with a red target cross, six joint sliders, target X, Y, Z and roll sliders, a telemetry readout and a Solve IK button">

*the dashboard at the home pose. real output of `python main.py`*

## What is it?

Helios (it started out as CHIRON, u can still see the name in the title bar) is a robot arm u can poke at. drag a joint slider and the arm moves. set a target with the X/Y/Z and roll/pitch/yaw sliders, press **Solve IK**, and it tries to reach it. the panel on the right shows the hand position, the Jacobian condition number, gravity torques for every joint, what a strain gauge on joint 2 would read, the cost field and the Lyapunov check.

everything is in one file, [`main.py`](main.py), about 300 lines.

```mermaid
flowchart LR
  S["joint sliders"] --> FK["forward kinematics<br/>(DH)"]
  FK --> J["geometric Jacobian"]
  J --> IK["IK<br/>(damped least squares)"]
  IK --> IC["impedance control"]
  IC --> P["live 3D plot"]
  FK --> G["gravity torques<br/>(Newton-Euler)"]
  G --> TS["torque sensor sim"]
  IC --> L["Lyapunov check"]
```

## Features

| module | what it does |
|---|---|
| **forward kinematics** | [Denavit–Hartenberg](https://en.wikipedia.org/wiki/Denavit%E2%80%93Hartenberg_parameters) chain, 4x4 transforms, the position of every link |
| **geometric Jacobian** | 6x6 J plus its condition number, for spotting singularities |
| **damped least squares IK** | iterative solver: `q += Jᵀ (J Jᵀ + λ²I)⁻¹ e`, up to 200 steps |
| **Newton–Euler gravity** | static gravity torques with mass, centre of mass and inertia per link |
| **impedance control** | a Cartesian spring-damper plus a Lyapunov function |
| **cost field** | torque + obstacle + conditioning cost, with a Boltzmann sampling probability (the start of an RRT* planner) |
| **torque sensor sim** | flexure strain (µε) and Wheatstone bridge voltage (mV) for a joint torque |
| **cycloidal drive** | 35 lobes → 35:1 ratio |
| **dashboard** | live 3D arm, 6 joint sliders, target sliders, Solve IK, telemetry |

the arm, as DH parameters:

| joint | a (m) | α (rad) | d (m) | θ offset |
|---|---|---|---|---|
| 1 | 0.000 | 0 | 0.175 | 0 |
| 2 | 0.000 | −π/2 | 0.000 | −π/2 |
| 3 | 0.350 | 0 | 0.000 | 0 |
| 4 | 0.050 | −π/2 | 0.350 | 0 |
| 5 | 0.000 | +π/2 | 0.000 | 0 |
| 6 | 0.000 | −π/2 | 0.100 | 0 |

## Running it

needs Python 3.9+ with [NumPy](https://numpy.org/), [SciPy](https://scipy.org/) and [matplotlib](https://matplotlib.org/).

```bash
git clone https://github.com/hexa3/helios.git
cd helios
pip install numpy scipy matplotlib
python main.py
```

u can also import the pieces:

```python
import numpy as np
from main import forward_kinematics, ik_dls, newton_euler_gravity

q = np.array([0.0, -np.pi/4, np.pi/2, 0.0, np.pi/4, 0.0])   # home
T_ee, positions = forward_kinematics(q)    # 4x4 hand pose, 7x3 joint positions

T_target = np.eye(4)
T_target[:3, 3] = [0.5, 0.0, 0.5]
q_sol = ik_dls(T_target, q)
tau_g = newton_euler_gravity(q_sol)        # gravity torque per joint, Nm
```

## Known issues

its a prototype, and some of the maths isnt right yet. these are from running the code as it is now:

- **the home pose is upside down**: at `q_home` the hand ends up at about (0.297, −0.297, −0.296) m, below the base
- **the Jacobian is singular**: the condition number is ~10¹⁶ to 10¹⁸ (the dashboard shows `inf`), so IK steps go in weird directions
- **IK doesnt converge**: from home, solving for (0.5, 0, 0.5) stops 8.5 cm away after 200 steps, with joint 3 at 4.04 rad (past the slider limit of ±π)

<img src="docs/dashboard-ik.png" width="900" alt="The dashboard after Solve IK: the arm bent towards the target but stopping short of it, with joint 3 past the end of its slider">

*after pressing Solve IK: close, but not there*

## To be implemented

- fix the stuff above
- **full RRT\* planner**: hook the cost field up to an actual tree-based planner with collision avoidance
- **dynamic Newton–Euler**: velocities, accelerations, Coriolis and centrifugal terms, not just gravity

## License

[MIT](LICENSE)

## Contact

if u have any questions (or know where my sign error is) [email me](mailto:hello@sheheryar.xyz) or open an issue :)

---

[home](https://sheheryar.xyz) · [all projects](https://sheheryar.xyz/projects) · [repository](https://github.com/hexa3/helios)
