import mujoco
import mujoco.viewer
import numpy as np
import time

# Define MuJoCo model using XML
xml = """
<mujoco model="test_robot">
    <option timestep="0.002" gravity="0 0 -9.81"/>

    <worldbody>
        <!-- Ground -->
        <geom name="floor"
              type="plane"
              size="5 5 0.1"
              rgba="0.7 0.7 0.7 1"/>

        <!-- Fixed base -->
        <body name="base" pos="0 0 0.5">
            <geom type="box"
                  size="0.1 0.1 0.1"
                  rgba="0.2 0.2 0.8 1"/>

            <!-- Rotating arm -->
            <body name="arm" pos="0 0 0.1">
                <joint name="shoulder"
                       type="hinge"
                       axis="0 1 0"
                       range="-90 90"/>

                <geom type="capsule"
                      fromto="0 0 0 0 0 0.5"
                      size="0.04"
                      rgba="0.8 0.2 0.2 1"/>

                <!-- End effector -->
                <body name="end_effector" pos="0 0 0.5">
                    <joint name="elbow"
                           type="hinge"
                           axis="0 1 0"
                           range="-90 90"/>

                    <geom type="capsule"
                          fromto="0 0 0 0 0 0.3"
                          size="0.03"
                          rgba="0.2 0.8 0.2 1"/>
                </body>
            </body>
        </body>
    </worldbody>

    <actuator>
        <position name="shoulder_motor"
                  joint="shoulder"
                  kp="50"
                  ctrlrange="-1.57 1.57"/>

        <position name="elbow_motor"
                  joint="elbow"
                  kp="50"
                  ctrlrange="-1.57 1.57"/>
    </actuator>
</mujoco>
"""

# Load model
model = mujoco.MjModel.from_xml_string(xml)
data = mujoco.MjData(model)

# Open simulation viewer
with mujoco.viewer.launch_passive(model, data) as viewer:

    start_time = time.time()

    while viewer.is_running():

        t = time.time() - start_time

        # Example sinusoidal joint control
        data.ctrl[0] = 0.5 * np.sin(t)
        data.ctrl[1] = 0.5 * np.cos(t)

        # Simulation step
        mujoco.mj_step(model, data)

        # Sync viewer
        viewer.sync()

        time.sleep(model.opt.timestep) 