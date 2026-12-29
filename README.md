# Humanoid Robotics from Scratch (MuJoCo)

A hands-on, concept-by-concept journey building an articulated humanoid robot from scratch in **MuJoCo** — from a single falling rigid body to balance, walking gaits, and control.

---

## Learning Log

### Module 1: Rigid Bodies, Coordinate Frames, Mass & Inertia
- **Files:** `modules/01_rigid_bodies/torso.xml`, `modules/01_rigid_bodies/run.py`
- **What You Learned:**
  - Every object lives inside `<worldbody>` (global Z-up frame) and child `<body>` frames are defined relative to their parent.
  - A `<body>` is just a coordinate frame; its `<geom>` children define its shape, collisions, mass, and inertia tensor (computed automatically from geometry + `density`).
  - Without a joint, a body is welded to its parent. Adding `<freejoint/>` gives it 6 Degrees of Freedom (`nq = 7` with quaternion orientation, `nv = 6` linear + angular velocities).
- **Where It Is Useful:**
  - Designing URDF/MJCF robot models for simulation, verifying CAD mass/inertia properties, and understanding floating-base state representations (`qpos`, `qvel`) used in every legged robot controller and RL environment.

### Module 2: Kinematic Trees, Hinge Joints & Full Humanoid Skeleton
- **Files:** `modules/02_kinematic_tree/humanoid.xml`, `modules/02_kinematic_tree/run.py`
- **What You Learned:**
  - **Kinematic trees**: Nesting parent → child bodies (`pelvis` → `torso` → `head`/`arms` and `pelvis` → `thigh` → `shin` → `foot`) so motion propagates down the chain.
  - **1-DoF hinge joints** (`type="hinge"`): Defining rotation axes (pitch `0 1 0`, roll `1 0 0`), anatomical joint limits (`range`), and passive joint `damping`.
  - How total Degrees of Freedom scale (`14` bodies, `17` joints, `nq = 23`, `nv = 22`, `48.16 kg`), and why an unactuated skeleton collapses under gravity.
- **Where It Is Useful:**
  - Defining robot morphology and joint limits in humanoids (like Unitree G1, Tesla Optimus, Atlas), preventing mechanical self-damage in hardware, and structuring forward/inverse kinematics chains.

### Module 3: Contacts, Collisions & Ground Reaction Forces
- **Files:** `modules/03_contacts_and_forces/humanoid_contacts.xml`, `modules/03_contacts_and_forces/run.py`
- **What You Learned:**
  - **Collision filtering** (`contype` and `conaffinity` bitmasks): Allowing feet and limbs to collide with the ground while preventing unwanted self-collisions between adjacent body parts.
  - **Surface friction & soft contacts**: Tuning `friction` (sliding, torsional, rolling) and `solref` on rubber foot pads, and testing on a 5° sloped pad.
  - **Ground Reaction Forces (GRFs)**: Reading `data.ncon`, `data.contact`, and `mujoco.mj_contactForce()` to measure normal force ($F_n$) and tangential friction ($F_t$), plus visualizing contact points and force arrows in the 3D viewer.
- **Where It Is Useful:**
  - Preventing foot slip in bipedal walking, detecting heel-strike / toe-off gait phases, tuning sim-to-real ground contact physics, and computing Center of Pressure (CoP) / Zero Moment Point (ZMP) for balance.
