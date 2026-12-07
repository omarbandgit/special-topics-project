Special Topics Project
Omar Banda
Mech 5390
University of Texas at El Paso
1 project objective:
create a simulation with a link going from point A to B avoiding an obstacle located in the position. the simulations were developed using python, numpy, mujoco, with equations used from class powerpoints
2 Confriguration:
the parametes used for links are 1m for link 1 and 2 with a link radius of 0.04
obstacle radius of 0.15 and joint angles of 0 and 90 degrees with time step of 0.002 seconds
3 Software requirements:
developed and tested with ubuntu with linux 2(WLS2), python with numpy and mujoco
4 Project files:
kinematics.py, controller.py, trajectory.py, obstracle_avoidance.py, visualization.py, specialtopics.xml, specialtopics-obstacle.xml, simulation.py, simulation_obstacle.py, simulation_collision.py, and simulation_avoidance.py
5 Math approach:
forward kinematics, inverse kinematics, jacobian matrix, trajectory generation, collision detection, baseline controller with gains of kp=20 and Kd=5
6 obstacle avoidance plan: 
the approach was to use a pd controller and a multi segment trajectory to avoid the obstacle with gains of Kp=100 and Kd=30
the link will rotate around the obstacle, extend and adjust to the point of position. then the trajectory was sectioned into four segments of 5,5,3, and 3 seconds
with 5 seconds to allow it to settle in final position
7 Executing simulations:
without obstacle python simulation.py, with obstacle python simulation_collision.py and python simulation_avoidance.py for obstacle avoidance
it will display the links in green and red colors. blue for obsticle, yellow and magenta for desired and actual trajectory
8 simulaiton results
without obstacle, fianl position error 1.732. baseline with obstacle final 545.271, minimum surface clearance -1.196, collision time steps 4117, collision duration 8.234
propased approach final 0.0444, minimum 130,521, collision time 0, collision duration 0.
the results showed that the basline controller reached the final position with a small error and with the propsed obstacle avoidance strategy it allowed the link to reach the desired final position without collision during simulaiton.
both apporaches used the same links and parameters but with differencet controllers,gains,trajectoreis and trajectory durations.
9 conclusion:
the results showed that a cartesian pd controller without obstacle avoidance was unable to reach the desired final position with the obstacl.
the joint space pd controller with a multi segment trjaectory was able to avoid the obstacle and reach the desired final positon with a smaller position error.
the approach demonstrated obstacle avoidance and obstacle configuration.
