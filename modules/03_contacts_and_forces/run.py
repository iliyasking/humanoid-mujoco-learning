"""Module 3: Contacts, Collisions & Ground Reaction Forces.

Demonstrates collision filtering (contype/conaffinity), surface friction,
contact softness (solref), and live visualization + inspection of Ground
Reaction Forces (GRFs) using mj_contactForce.
"""

from pathlib import Path
import time

import mujoco
import mujoco.viewer
import numpy as np


def main() -> None:
    xml_path = Path(__file__).resolve().parent / "humanoid_contacts.xml"
    model = mujoco.MjModel.from_xml_path(str(xml_path))
    data = mujoco.MjData(model)

    print("=== Module 3: Contacts & Ground Reaction Forces ===")
    print("Contact points & force arrows are enabled in the 3D viewer.")
    print("Watch the terminal for live normal & friction forces (in Newtons).\n")

    last_print_t = -1.0
    force_vec = np.zeros(6)

    with mujoco.viewer.launch_passive(model, data) as viewer:
        # Visualize contact points and contact force arrows in the 3D viewer.
        viewer.opt.flags[mujoco.mjtVisFlag.mjVIS_CONTACTPOINT] = True
        viewer.opt.flags[mujoco.mjtVisFlag.mjVIS_CONTACTFORCE] = True

        while viewer.is_running():
            step_start = time.time()
            mujoco.mj_step(model, data)
            viewer.sync()

            if data.time - last_print_t >= 0.5:
                last_print_t = data.time
                total_normal = 0.0
                active = []
                for i in range(data.ncon):
                    con = data.contact[i]
                    g1 = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, con.geom1)
                    g2 = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, con.geom2)
                    mujoco.mj_contactForce(model, data, i, force_vec)
                    fn = float(force_vec[0])  # normal force in contact frame
                    ft = float(np.linalg.norm(force_vec[1:3]))  # tangential friction
                    total_normal += fn
                    active.append(f"{g1}<->{g2}: Fn={fn:5.1f}N, Ft={ft:4.1f}N")

                print(f"t={data.time:5.2f}s | ncon={data.ncon:2d} | total_Fn={total_normal:6.1f}N")
                for line in active[:4]:
                    print(f"   {line}")

            dt_left = model.opt.timestep - (time.time() - step_start)
            if dt_left > 0:
                time.sleep(dt_left)


if __name__ == "__main__":
    main()
