"""Module 1: Rigid Bodies, Coordinate Frames, Mass & Inertia.

Loads a simple torso + head rigid body with a 6-DoF freejoint, prints its
MuJoCo-computed physical properties (mass, inertia, CoM), and simulates it
falling onto the floor under gravity.
"""

from pathlib import Path
import time

import mujoco
import mujoco.viewer


def main() -> None:
    xml_path = Path(__file__).resolve().parent / "torso.xml"
    model = mujoco.MjModel.from_xml_path(str(xml_path))
    data = mujoco.MjData(model)

    mujoco.mj_forward(model, data)

    torso_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "torso")
    print("=== Module 1: Rigid Body Properties ===")
    print(f"Total bodies (including world): {model.nbody}")
    print(f"Torso mass (kg): {model.body_mass[torso_id]:.3f}")
    print(f"Torso diagonal inertia (kg*m^2): {model.body_inertia[torso_id]}")
    print(f"Torso initial CoM (world xyz): {data.xipos[torso_id]}")
    print(f"qpos size: {model.nq} (3 pos + 4 quat), qvel size: {model.nv} (3 lin + 3 ang)")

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
