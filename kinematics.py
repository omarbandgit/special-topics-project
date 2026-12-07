import numpy as np
# Length of arm links
L1 = 1
L2 = 1
def forward_kinematics(theta1, theta2):
    x = L1*np.cos(theta1)+L2*np.cos(theta1+theta2)
    y = L1*np.sin(theta1)+L2*np.sin(theta1+theta2)

    return np.array([x, y])
# For Jacobian
def jacobian(theta1, theta2):
    J11 = -L1*np.sin(theta1)-L2*np.sin(theta1+theta2)
    J12 = -L2*np.sin(theta1+theta2)
    J21 = L1*np.cos(theta1)+L2*np.cos(theta1+theta2)
    J22 = L2*np.cos(theta1+theta2)
    return np.array([[J11, J12], [J21, J22]])
def joint_positions(theta1, theta2):
    # Calculates the x and y coordinates for the joints
    P0 = np.array([0.0, 0.0])
    P1 = np.array([L1*np.cos(theta1), L1*np.sin(theta1)])
    P2 = forward_kinematics(theta1, theta2)
    return P0, P1, P2
#inverse kinematics
def inverse_kinematics(x,y):
    cos_theta2=(x**2+y**2-L1**2-L2**2)/(2*L1*L2)
#prevents the function from continuiing with an invalid position
    if cos_theta2<-1 or cos_theta2>1:
        raise ValueError("desired position is outside the reachable workspace")
    theta2_positive = np.arccos(cos_theta2)
    theta2_negative = -np.arccos(cos_theta2)
    alpha=np.arctan2(y,x)
#calculates the two different values of beta
    beta_positive = np.arctan2(
        L2*np.sin(theta2_positive),
        L1 + L2*np.cos(theta2_positive)
    )

    beta_negative = np.arctan2(
        L2*np.sin(theta2_negative),
        L1 + L2*np.cos(theta2_negative)
    )
#finding the four joint angles needed for both configurations
    theta1_positive=alpha-beta_positive
    theta1_negative=alpha-beta_negative
#groups the corresponding positive and negative solutios
    configuration1=np.array([theta1_positive,theta2_positive])
    configuration2=np.array([theta1_negative,theta2_negative])
    return configuration1,configuration2
if __name__ == "__main__":
    # Degrees for joints
    theta1 = np.deg2rad(0)
    theta2 = np.deg2rad(90)
    # Calculates the end effector position
    position = forward_kinematics(theta1, theta2)
    print("End effector coordinates:", position)
    J = jacobian(theta1, theta2)
    print("Jacobian matrix:")
    print(J)
    P0, P1, P2 = joint_positions(theta1, theta2)
    print("Base position:", P0)
    print("Elbow position:", P1)
    print("End effector position:", P2)
    print("\nInverse kinematics test:")
    x = 0.5
    y = 1.5
    configuration1, configuration2 = inverse_kinematics(x, y)
    print("configuration 1:", np.rad2deg(configuration1))
    print("configuration 2:", np.rad2deg(configuration2))
    position1 = forward_kinematics(configuration1[0], configuration1[1])
    position2 = forward_kinematics(configuration2[0], configuration2[1])
    print("configuration 1 position:", position1)
    print("configuration 2 position:", position2)
