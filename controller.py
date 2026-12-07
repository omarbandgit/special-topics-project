#importing files for matrix and array calcs, and functions from kinematic
import numpy as np
from kinematics import forward_kinematics,jacobian
#using proportional controller to calculate the positon error, cartesian, and the force needed for the position
def proportional_controller(theta1,theta2,desired_position,Kp):
#using forward kinematics to calcualte current position and the jacobian matrix for the cartisian force
    current_position= forward_kinematics(theta1,theta2)
    j=jacobian(theta1,theta2)
#caculating position error from its current position to its desired position
    error=desired_position - current_position
#calcculating cartesian force using position error and the porpotional gain
    F= Kp* error
#calculating torque needed for joints using jacobian and force
    torque= j.T @ F
    return torque
#implementing pd controller with velocity and positon with deriative gain to find the joint torque using both
def pd_controller(theta1,theta2,joint_velocity,desired_position,desired_velocity,Kp,Kd):
    current_position=forward_kinematics(theta1,theta2)
    j=jacobian(theta1,theta2)
#to obtian linear velocity using jacobian and joing angular velocity
    current_velocity= j@ joint_velocity
#to reduce overshooting
    error=desired_position -current_position
    velocity_error=desired_velocity - current_velocity
#pd controller equation to calcualte the cartsian force with position and veloctiy errors
    F=Kp*error+ Kd*velocity_error
    torque=j.T@ F
    return torque
#joint space function
def joint_pd_controller(q,q_dot,q_desired,
                        q_dot_desired,Kp,Kd):
    error=q_desired-q
    velocity_error=q_dot_desired-q_dot
    torque=Kp*error+Kd*velocity_error
    return torque
#tests for controller to verify joint toruqe and prevents testing code from running when imported to a new filee
if __name__=="__main__":
    theta1=np.deg2rad(0)
    theta2=np.deg2rad(90)
    desired_position= np.array([1.5, 1.5])
    Kp=20
    torque= proportional_controller(theta1,theta2,desired_position,Kp)
    print("joint torque:",torque)
    theta1=np.deg2rad(0)
    theta2=np.deg2rad(90)
    joint_velocity=np.array([0.2,0.1])
    desired_position=np.array([1.2,1.4])
    desired_velocity=np.array([0,0])
    Kp=20
    Kd=5
    torque_pd=pd_controller(theta1,theta2,joint_velocity,
                           desired_position,desired_velocity,
                           Kp,Kd)
    print("pd joint torque:",torque_pd)
    print("\njoint-space pd controller test:")
    q = np.array([0.2, 0.8])
    q_desired = np.array([0.5, 0.4])
    q_dot = np.array([0.1, -0.2])
    q_dot_desired = np.array([0.0, 0.0])
    Kp = 20
    Kd = 5
    torque_joint_pd = joint_pd_controller(
        q, q_dot, q_desired, q_dot_desired, Kp, Kd
    )
    print("joint-space pd torque:", torque_joint_pd)
