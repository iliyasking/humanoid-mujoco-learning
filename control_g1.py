"""Control script for the Unitree G1 humanoid in MuJoCo.

Loads the Unitree G1 scene, resets to the 'stand' keyframe, prints all
actuators, and runs a real-time passive viewer loop where the robot holds its
standing pose while waving its right arm via sine-wave targets on the right
shoulder and elbow actuators.
"""

import math
from pathlib import Path
import time

import mujoco
import mujoco.viewer


def main() -> None:
    scene_path = (
        Path(__file__).resolve().parent
        / "mujoco_menagerie"
        / "unitree_g1"
        / "scene.xml"
    )
    model = mujoco.MjModel.from_xml_path(str(scene_path))
    data = mujoco.MjData(model)

    # Reset to the built-in 'stand' keyframe if available.
    stand_key_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_KEY, "stand")
    if stand_key_id != -1:
        mujoco.mj_resetDataKeyframe(model, data, stand_key_id)
        print(f"Reset to 'stand' keyframe (id={stand_key_id}).")
    else:
        print("Warning: 'stand' keyframe not found; using default pose.")

    stand_ctrl = data.ctrl.copy()

    # Print all actuator names and indices.
    print(f"\nActuators ({model.nu} total):")
    for idx in range(model.nu):
        name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_ACTUATOR, idx)
        print(f"  [{idx:2d}] {name}")

    # Look up right shoulder and elbow actuators for the waving motion.
    r_shoulder_pitch = mujoco.mj_name2id(
        model, mujoco.mjtObj.mjOBJ_ACTUATOR, "right_shoulder_pitch_joint"
    )
    r_shoulder_roll = mujoco.mj_name2id(
        model, mujoco.mjtObj.mjOBJ_ACTUATOR, "right_shoulder_roll_joint"
    )
    r_elbow = mujoco.mj_name2id(
        model, mujoco.mjtObj.mjOBJ_ACTUATOR, "right_elbow_joint"
    )

    print("\nLaunching MuJoCo viewer...")
    with mujoco.viewer.launch_passive(model, data) as viewer:
        while viewer.is_running():
            step_start = time.time()
            t = data.time

            # Hold the standing pose across all position actuators.
            data.ctrl[:] = stand_ctrl

            # Smoothly oscillate the right shoulder and elbow to wave the right arm.
            if r_shoulder_pitch != -1:
                data.ctrl[r_shoulder_pitch] = -0.8 + 0.35 * math.sin(2.0 * math.pi * 0.5 * t)
            if r_shoulder_roll != -1:
                data.ctrl[r_shoulder_roll] = -0.4 + 0.25 * math.sin(2.0 * math.pi * 0.5 * t)
            if r_elbow != -1:
                data.ctrl[r_elbow] = 0.5 + 0.45 * math.sin(2.0 * math.pi * 1.0 * t)

            mujoco.mj_step(model, data)
            viewer.sync()

            time_until_next_step = model.opt.timestep - (time.time() - step_start)
            if time_until_next_step > 0:
                time.sleep(time_until_next_step)


if __name__ == "__main__":
    main()
