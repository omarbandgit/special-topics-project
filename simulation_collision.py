import numpy as np
import mujoco
import mujoco.viewer
import time
from controller import pd_controller
from kinematics import forward_kinematics
from trajectory import cubic_trajectory
from obstacle_avoidance import collision_detection
from visualization import draw_trajectory
#adds the xml file 
model=mujoco.MjModel.from_xml_path("specialtopics-obstacle.xml")
data=mujoco.MjData(model)
#prints the velocitie and position for the joints
print("joint position:",data.qpos)
print("joint velocities:",data.qvel)
#updates functions and coordinates without starting simulation 
data.qpos[0]= np.deg2rad(0)
data.qpos[1]= np.deg2rad(90)
mujoco.mj_forward(model,data)
print("end effector coords:",data.site("end effector").xpos)
#reuses function without changing equations
theta1= data.qpos[0]
theta2= data.qpos[1]
position_fk= forward_kinematics(theta1,theta2)
#retrieves joint data from mujoco then sends it to forward kinematics func
position_mujoco= data.site("end effector").xpos[:2]
#calculates the difference between end effector coords from forward kinematics
error= position_mujoco - position_fk
print("forward kinematics coords:", position_fk)
print("mujoco coords:", position_mujoco)
print("position error:",error)
#setting start and final position and velocities to stop at its location
start_position=np.array([1,1])
final_position=np.array([0.5,1.5])
T=5
simulation_duration=10
# stores the end-effector positions
planned_trajectory = []
# generates 300 points along the desired trajectory
for t in np.linspace(0, T, 300):
# calculates the desired position and velocity
    position, velocity = cubic_trajectory(
        start_position, final_position, t, T
    )
# stores the desired position for visualization
    planned_trajectory.append(position)
#setting gain values from controller
Kp=20
Kd=5
#matches the dimensions for obstacle position
O=np.array([0.75,1.25])
obstacle_radius=0.15
link_radius=0.04
#record the values
time_history = []
desired_history = []
actual_history = []
error_history = []
torque_history = []
clearance1_history = []
clearance2_history = []
minimum_clearance_history = []
collision_history = []
#visualizes mujoco with python code and excecute simualtion loop
with mujoco.viewer.launch_passive(model,data) as viewer:
#Sets the camera to focus on the robot workspace
    viewer.cam.lookat[:] = [0.5, 0.5, 0.0]
#sets the camera distance to capture the entire robot
    viewer.cam.distance = 5.0
#sets the horizontal orientation of the camera
    viewer.cam.azimuth = 90
#sets the camera to a top-down view
    viewer.cam.elevation = -90
    while viewer.is_running() and data.time<simulation_duration:
         step_start=time.time()
#setting angular positons for joints and angular velocities
         theta1=data.qpos[0]
         theta2=data.qpos[1]
         joint_velocity=data.qvel[:2].copy()

         collision, c1, c2 = collision_detection(
             theta1, theta2, O, obstacle_radius, link_radius
         )

         minimum_clearance = min(c1, c2)
#calculates the actual cartesian coords with joint angles obtain from mujo
         actual_position=forward_kinematics(theta1,theta2)
#calculate the disred position and velocity
         desired_position, desired_velocity = cubic_trajectory(start_position, final_position, data.time, T)
#calculates the magnitued of trajectory tracking error
         tracking_error=np.linalg.norm(desired_position-actual_position)
#uses the equation developed for controller file
         torque=pd_controller(theta1,theta2,joint_velocity,
                              desired_position,desired_velocity,Kp,Kd)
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

# locks the viewer to update the trajectory lines
         with viewer.lock():
# clears previous trajectory geometries
             viewer.user_scn.ngeom = 0
# displays the desired trajectory in yellow
             draw_trajectory(
                 viewer.user_scn,
                 planned_trajectory,
                 [1, 1, 0, 1]
             )
# displays the actual trajectory in magenta
             draw_trajectory(
                 viewer.user_scn,
                 actual_history[::25],
                 [1, 0, 1, 1]
             )
# updates the simulation viewer
         viewer.sync()
#sychronize simulation speed with real time
         time_until_next_step=model.opt.timestep -(time.time()-step_start)
         if time_until_next_step>0:
             time.sleep(time_until_next_step)
#seperate the values
mujoco.mj_forward(model, data)

actual_final_position = data.site("end effector").xpos[:2].copy()
#finds final position with change of final and actual positon
final_error = final_position - actual_final_position
print("simulation time:", data.time)
print("desired final position:", final_position)
print("actual final position:", actual_final_position)
print("final position error:", final_error)
print("total error:", np.linalg.norm(final_error))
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
    "baseline_collision_data.csv",
    results,
    delimiter=",",
    header="Time,Desired_X,Desired_Y,Actual_X,Actual_Y,Tracking_Error,Torque_1,Torque_2,Clearance_1,Clearance_2,Minimum_Clearance,Collision",
    comments=""
)
print("Data matrix shape:", results.shape)
print("Simulation data saved successfully")
#records teh number of timesteps, clearance, and time spent in collision
minimum_recorded_clearance = min(minimum_clearance_history)
collision_steps = sum(collision_history)
collision_duration = collision_steps * model.opt.timestep
print("Minimum recorded clearance:", minimum_recorded_clearance)
print("Collision time steps:", collision_steps)
print("Collision duration:", collision_duration, "seconds")
