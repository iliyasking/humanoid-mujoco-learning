"""Module 2: Kinematic Trees, Hinge Joints & Full Humanoid Skeleton.

Builds an articulated humanoid skeleton with nested parent-child bodies and
1-DoF hinge joints, prints the kinematic tree summary (bodies, joints, DoFs),
and runs the passive simulation to show why actuators are needed to stand.
"""

from pathlib import Path
import time

import mujoco
import mujoco.viewer


def main() -> None:
    xml_path = Path(__file__).resolve().parent / "humanoid.xml"
    model = mujoco.MjModel.from_xml_path(str(xml_path))
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)

    total_mass = float(model.body_mass.sum())
    print("=== Module 2: Kinematic Tree Summary ===")
    print(f"Bodies: {model.nbody} | Joints: {model.njnt} | nq: {model.nq} | nv: {model.nv}")
    print(f"Total robot mass: {total_mass:.2f} kg\n")

    print("Joint list (index | name | type | range_rad):")
    for j in range(model.njnt):
        name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_JOINT, j)
        jtype = mujoco.mjtJoint(model.jnt_type[j]).name
        jrange = model.jnt_range[j]
        print(f"  [{j:2d}] {name:22s} | {jtype:10s} | [{jrange[0]:+.2f}, {jrange[1]:+.2f}]")

    with mujoco.viewer.launch_passive(model, data) as viewer:
        while viewer.is_running():
            step_start = time.time()
            mujoco.mj_step(model, data)
            viewer.sync()

            dt_left = model.opt.timestep - (time.time() - step_start)
            if dt_left > 0:
                time.sleep(dt_left)


if __name__ == "__main__":
    main()
