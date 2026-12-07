import numpy as np
from kinematics import joint_positions,inverse_kinematics
# determines the shortest distance between obstacle and robot link
def point_to_segment_distance(A,B,O):
# calculates the direction of link from starting point and vector point of obstacle
    v= B-A
    w= O-A
#calculates the paramter of obstacle from the endpoints of link
    u= np.dot(w,v) / np.dot(v,v) 
#restricts value from going past 1    
    u= np.clip(u,0,1)
#calculate the closest point to obstacle
    C=A+u*v
#calculate the distance outside of the function
    d=np.linalg.norm(O-C)
    return d
#calculates clearance between link and obstacle
def surface_clearance(A, B, O, obstacle_radius, link_radius):
#obtains centerline distance
    d = point_to_segment_distance(A, B, O)
#subtracts radil to obtain surface clearance
    c = d - obstacle_radius - link_radius
    return c
#calculates the detection between collision
def collision_detection(theta1, theta2, O, obstacle_radius, link_radius):
    P0, P1, P2 = joint_positions(theta1, theta2)
    c1 = surface_clearance(P0, P1, O, obstacle_radius, link_radius)
    c2 = surface_clearance(P1, P2, O, obstacle_radius, link_radius)
#collision conditions
    collision=c1<=0 or c2<=0
    return collision,c1,c2
#checks the clearance of the trajectory
#checks the clearance of the trajectory
def check_trajectory_clearance(q_start,q_end,O,
                               obstacle_radius,link_radius,
                               num_samples=101):
    samples=np.linspace(0,1,num_samples)
    minimum_clearance_history=[]
    collision_history=[]

    for s in samples:
        q=q_start+s*(q_end-q_start)

        collision,c1,c2=collision_detection(
            q[0],q[1],O,obstacle_radius,link_radius
        )

        minimum_clearance=min(c1,c2)
        minimum_clearance_history.append(minimum_clearance)
        collision_history.append(collision)

    minimum_recorded_clearance=min(minimum_clearance_history)
    collision_detected=any(collision_history)

    return collision_detected,minimum_recorded_clearance
#sames as previous files
if __name__ == "__main__":
    theta1 = np.deg2rad(0)
    theta2 = np.deg2rad(90)
#obtaines coords of joings
    P0, P1, P2 = joint_positions(theta1, theta2)
    O = np.array([0.75, 1.25])
#calculates the distance between link 2 and obstacle
    d1=point_to_segment_distance(P0,P1,O)
    d2=point_to_segment_distance(P1,P2,O)
    print("link 1 distance:",d1)
    print("link 2 distance:",d2)
    obstacle_radius = 0.15
    link_radius = 0.04
    c1=surface_clearance(P0,P1,O,obstacle_radius,link_radius)
    c2=surface_clearance(P1,P2,O,obstacle_radius,link_radius)
    print("link 1 clearance:",c1)
    print("link 2 clearance:",c2)
    collision, c1, c2 = collision_detection(
        theta1, theta2, O, obstacle_radius, link_radius
    )

    print("collision detected:", collision)
    print("\nSecond collision test:")

    theta1 = np.deg2rad(15)
    theta2 = np.deg2rad(90)

    collision, c1, c2 = collision_detection(
        theta1, theta2, O, obstacle_radius, link_radius
    )
    print("link 1 clearance:", c1)
    print("link 2 clearance:", c2)
    print("collision detected:", collision)
    print("\nfinal configuration collision test:")
    x = 0.5
    y = 1.5
    configuration1, configuration2 = inverse_kinematics(x, y)
    collision1, c1, c2 = collision_detection(
        configuration1[0],
        configuration1[1],
        O,
        obstacle_radius,
        link_radius
    )
    print("\nConfiguration 1:")
    print("Joint angles:", np.rad2deg(configuration1))
    print("Link 1 clearance:", c1)
    print("Link 2 clearance:", c2)
    print("Collision detected:", collision1)
    collision2, c1, c2 = collision_detection(
        configuration2[0],
        configuration2[1],
        O,
        obstacle_radius,
        link_radius
    )
    print("\nConfiguration 2:")
    print("Joint angles:", np.rad2deg(configuration2))
    print("Link 1 clearance:", c1)
    print("Link 2 clearance:", c2)
    print("Collision detected:", collision2)
    print("\nTrajectory clearance test:")
    q_initial = np.deg2rad([0, 90])
    q_waypoint1 = np.deg2rad([0, -120])
    q_waypoint2 = np.deg2rad([130, -120])
    q_waypoint3 = np.array([np.deg2rad(130), configuration2[1]])
    q_final = configuration2
    collision_segment1, clearance_segment1 = check_trajectory_clearance(
        q_initial,
        q_waypoint1,
        O,
        obstacle_radius,
        link_radius
    )
    print("\nSegment 1:")
    print("minimum clearance:", clearance_segment1)
    print("collision detected:", collision_segment1)
    collision_segment2, clearance_segment2 = check_trajectory_clearance(
        q_waypoint1,
        q_waypoint2,
        O,
        obstacle_radius,
        link_radius
    )
    print("\nSegment 2:")
    print("minimum clearance:", clearance_segment2)
    print("collision detected:", collision_segment2)
    collision_segment3, clearance_segment3 = check_trajectory_clearance(
        q_waypoint2,
        q_final,
        O,
        obstacle_radius,
        link_radius
    )
    print("\nSegment 3:")
    print("minimum clearance:", clearance_segment3)
    print("collision detected:", collision_segment3)
    collision_segment4, clearance_segment4 = check_trajectory_clearance(
        q_waypoint3,
        q_final,
        O,
        obstacle_radius,
        link_radius
    )
    print("\nSegment 4:")
    print("minimum clearance:", clearance_segment4)
    print("collision detected:", collision_segment4)
