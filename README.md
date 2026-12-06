# 3-DOF Robot Arm — Inverse Kinematics

![3-DOF arm following a figure-8 path](demo_figure8.gif)

An analytical **forward and inverse kinematics** solver for a 3-DOF robot arm, written in Python with NumPy, plus a 3D animation that shows the arm tracking a target path in real time.

## Features

- **Forward kinematics (FK):** joint angles → end-effector position
- **Closed-form inverse kinematics (IK):** end-effector position → joint angles, using geometry and the law of cosines
- **Both IK solutions:** elbow-up and elbow-down configurations
- **Workspace check:** unreachable targets raise a clear error
- **3D animation:** the arm follows a figure-8, circle or square path, with live joint-angle plots
- **Unit tests:** IK is verified against FK on 400 random reachable points

## The robot

| Joint | Motion | Symbol |
|---|---|---|
| Base | rotation around the vertical axis (yaw) | θ1 |
| Shoulder | pitch, measured from the horizontal | θ2 |
| Elbow | pitch, measured relative to the upper arm | θ3 |

Link lengths: base height `L1 = 0.10 m`, upper arm `L2 = 0.15 m`, forearm `L3 = 0.10 m`.

## How it works

The key idea is to split the 3D problem into two 2D problems.

### Forward kinematics

**Side view** — the arm is a planar 2-link chain:

$$r = L_2\cos\theta_2 + L_3\cos(\theta_2+\theta_3)$$
$$z = L_1 + L_2\sin\theta_2 + L_3\sin(\theta_2+\theta_3)$$

**Top view** — the horizontal reach `r` is rotated by the base angle:

$$x = r\cos\theta_1, \qquad y = r\sin\theta_1$$

### Inverse kinematics

1. **Base angle** from the top view: $\theta_1 = \mathrm{atan2}(y, x)$
2. **Reduce to 2D:** $r = \sqrt{x^2+y^2}$, $s = z - L_1$
3. **Elbow angle** from the law of cosines:

$$D = \frac{r^2 + s^2 - L_2^2 - L_3^2}{2L_2L_3}, \qquad \theta_3 = \mathrm{atan2}\left(\pm\sqrt{1-D^2},\ D\right)$$

   If $|D| > 1$ the target is outside the workspace. The ± sign selects elbow-up or elbow-down.

4. **Shoulder angle:**

$$\theta_2 = \mathrm{atan2}(s, r) - \mathrm{atan2}\left(L_3\sin\theta_3,\ L_2 + L_3\cos\theta_3\right)$$

Every IK result is validated by feeding it back into FK and checking that the arm reaches the original target.

## Project structure

```
inverse-kinematics-3dof/
├── kinematics.py        # FK and IK solver
├── animate.py           # 3D animation and GIF export
├── test_kinematics.py   # unit tests (pytest)
├── demo_figure8.gif     # demo animation
└── requirements.txt     # pinned dependencies
```

## Getting started

```bash
git clone https://github.com/berkayygocer/inverse-kinematics-3dof.git
cd inverse-kinematics-3dof
python -m venv .venv
source .venv/Scripts/activate      # Windows (Git Bash)
# source .venv/bin/activate        # Linux / macOS
pip install -r requirements.txt
```

## Usage

```bash
python kinematics.py               # solve IK for a sample target and verify with FK
python animate.py                  # figure-8 animation, saves demo_figure8.gif
python animate.py --path circle    # other paths: circle, square
python animate.py --no-gif         # show the animation without saving
pytest                             # run the unit tests
```

## What I learned

- Deriving closed-form IK by decomposing a 3D chain into top-view and side-view problems
- Why `atan2` is used instead of `atan`, and how floating-point error shows up in robotics code
- Handling multiple IK solutions and unreachable targets
- Verifying a new algorithm against a trusted one (IK against FK) with automated tests
- Building 3D animations and multi-panel figures with Matplotlib

## Next steps

- [ ] Joint limits and choosing the solution closest to the current pose
- [ ] Smooth trajectory generation between waypoints
- [ ] Port the solver to ROS 2 and drive a simulated arm in Gazebo

## License

MIT — see [LICENSE](LICENSE).
