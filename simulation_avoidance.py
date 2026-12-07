import numpy as np
import mujoco
import mujoco.viewer
import time
from controller import joint_pd_controller
from kinematics import forward_kinematics, inverse_kinematics
from trajectory import multi_segment_trajectory
from obstacle_avoidance import collision_detection
# imports the function used to display trajectories
from visualization import draw_trajectory
#this will run the simulations for 21 seconds, 16 of trajectory and 5 for final position
model = mujoco.MjModel.from_xml_path("specialtopics-obstacle.xml")
data = mujoco.MjData(model)
data.qpos[0] = np.deg2rad(0)
data.qpos[1] = np.deg2rad(90)
mujoco.mj_forward(model, data)
start_position = np.array([1.0, 1.0])
final_position = np.array([0.5, 1.5])
configuration1, configuration2 = inverse_kinematics(
    final_position[0], final_position[1]
)
waypoints = np.array([
    np.deg2rad([0, 90]),
    np.deg2rad([0, -120]),
    np.deg2rad([130, -120]),
    np.array([np.deg2rad(130), configuration2[1]]),
    configuration2
])
durations = [5, 5, 3, 3]
simulation_duration = 21
Kp = 100
Kd = 30
O = np.array([0.75, 1.25])
obstacle_radius = 0.15
link_radius = 0.04
# stores the desired end-effector positions
planned_trajectory = []
# divides the total trajectory duration into 300 samples
for t in np.linspace(0, sum(durations), 300):
# calculates the desired joint angles and angular velocities
    q_desired, q_dot_desired = multi_segment_trajectory(
        waypoints, durations, t
    )
#converts the desired joint angles into cartesian coordinates
    position = forward_kinematics(
        q_desired[0], q_desired[1]
    )
#stores the desired endeffector position
    planned_trajectory.append(position)
#same variable to use for collision simulation
time_history = []
desired_history = []
actual_history = []
error_history = []
torque_history = []
clearance1_history = []
clearance2_history = []
minimum_clearance_history = []
collision_history = []
#loop for forward kinematics and colision detection
with mujoco.viewer.launch_passive(model, data) as viewer:
#sets the camera to focus on the robot workspace
    viewer.cam.lookat[:] = [0.5, 0.5, 0.0]
#sets the camera distance to capture the entire robot
    viewer.cam.distance = 5.0
#sets the horizontal orientation of the camera
    viewer.cam.azimuth = 90
#sets the camera to a top-down view
    viewer.cam.elevation = -90
# displays the desired trajectory before the simulation begins
    with viewer.lock():
        viewer.user_scn.ngeom = 0
        draw_trajectory(
            viewer.user_scn,
            planned_trajectory,
            [1, 1, 0, 1]
        )
# updates the viewer before starting the simulation
    viewer.sync()
# allows five seconds to prepare the recording
    time.sleep(5)
    while viewer.is_running() and data.time < simulation_duration:
        step_start = time.time()
        q = data.qpos[:2].copy()
        q_dot = data.qvel[:2].copy()
        q_desired, q_dot_desired = multi_segment_trajectory(
            waypoints, durations, data.time
        )
        actual_position = forward_kinematics(q[0], q[1])
        desired_position = forward_kinematics(
            q_desired[0], q_desired[1]
        )
        tracking_error = np.linalg.norm(
            desired_position - actual_position
        )
        torque = joint_pd_controller(
            q, q_dot, q_desired, q_dot_desired, Kp, Kd
        )
        collision, c1, c2 = collision_detection(
            q[0], q[1], O, obstacle_radius, link_radius
        )
        minimum_clearance = min(c1, c2)
        time_history.append(data.time)
        desired_history.append(desired_position.copy())
        actual_history.append(actual_position.copy())
        error_history.append(tracking_error)
        torque_history.append(torque.copy())
        clearance1_history.append(c1)
        clearance2_history.append(c2)
        minimum_clearance_history.append(minimum_clearance)
        collision_history.append(collision)
        data.ctrl[:] = torque
        mujoco.mj_step(model, data)
# locks the viewer while modifying the geometries
        with viewer.lock():
# clears the previous custom trajectory geometries
            viewer.user_scn.ngeom = 0
# displays the desired trajectory in yellow
            draw_trajectory(
                viewer.user_scn,
                planned_trajectory,
                [1, 1, 0, 1]
            )
# displays the recorded actual trajectory purple
# sses every 25th position to reduce rendering workload
            draw_trajectory(
                viewer.user_scn,
                actual_history[::25],
                [1, 0, 1, 1]
            )
# updates the simulation viewer
        viewer.sync()
        time_until_next_step = model.opt.timestep - (
            time.time() - step_start
        )
        if time_until_next_step > 0:
            time.sleep(time_until_next_step)
# keeps the final position and trajectories visible for five seconds
    if viewer.is_running():
        time.sleep(5)
#calcualtes the finalr error and collision steps and duration
mujoco.mj_forward(model, data)
actual_final_position = data.site("end effector").xpos[:2].copy()
final_error = final_position - actual_final_position
minimum_recorded_clearance = min(minimum_clearance_history)
collision_steps = sum(collision_history)
collision_duration = collision_steps * model.opt.timestep
print("\nObstacle avoidance simulation results:")
print("simulation time:", data.time)
print("desired final position:", final_position)
print("actual final position:", actual_final_position)
print("final position error:", final_error)
print("total error:", np.linalg.norm(final_error))
print("minimum recorded clearance:", minimum_recorded_clearance)
print("collision time steps:", collision_steps)
print("collision duration:", collision_duration, "seconds")
#results
results = np.column_stack((
    time_history,
    desired_history,
    actual_history,
    error_history,
    torque_history,
    clearance1_history,
    clearance2_history,
    minimum_clearance_history,
    collision_history
))
np.savetxt(
    "obstacle_avoidance_data.csv",
    results,
    delimiter=",",
    header="Time,Desired_X,Desired_Y,Actual_X,Actual_Y,Tracking_Error,Torque_1,Torque_2,Clearance_1,Clearance_2,Minimum_Clearance,Collision",
    comments=""
)
print("data matrix shape:", results.shape)
print("simulation data saved successfully")
