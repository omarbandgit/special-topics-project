import numpy as np
#to calculate the trajectoru function with cartesian position and velocity
def cubic_trajectory(start_position,final_position,t,T):
    if T<=0:
        raise ValueError("trajectory duration must be psotitive")
#ensures trajectory cannot begin before zero secs
    if t<0:
        t=0
#ensures trajectory duration has exceeded and position remains at its psot
    if t>T:
        t=T
    s=(3*t**2)/(T**2)- (2*t**3)/(T**3)
    s_dot=(6*t)/(T**2)- (6*t**2)/(T**3)
#calculates the displacement vecotr using final and start position
    displacement= final_position-start_position
#findig the desired position using start and displacment
    desired_position= start_position+s*displacement
#calcualtes the desired cartesian velocity suing s dot and disp
    desired_velocity= s_dot*displacement
#returns both desired positon and velocity into pd controller
    return desired_position, desired_velocity
#determines the trajectory segment 
def multi_segment_trajectory(waypoints, durations, t):
    elapsed_time = 0.0
    for i in range(len(durations)):
        T = durations[i]
        if t < elapsed_time + T:
            local_time = t - elapsed_time
            q_desired, q_dot_desired = cubic_trajectory(
                waypoints[i],
                waypoints[i + 1],
                local_time,
                T
            )
            return q_desired, q_dot_desired
        elapsed_time += T
    return waypoints[-1].copy(), np.zeros_like(waypoints[-1])
#ensures code only runs when executed like other files
if __name__=="__main__":
    start_position= np.array([1,1])
    final_position= np.array([0.5,1.5])
    T=5
#iterate the selected time values
    test_times=[0,2.5,5,7]
    for t in test_times:
#calls trajectory funciton and stores outpus
        desired_position,desired_velocity= cubic_trajectory(start_position,final_position,t,T)
        print("time:",t,"seconds")
        print("desired position:",desired_position)
        print("desired velocity:",desired_velocity)
        print()
    print("\nMulti-segment trajectory test:")
    waypoints = np.deg2rad([
        [0, 90],
        [0, -120],
        [130, -120],
        [130, -75.52248781],
        [109.32629508, -75.52248781]
    ])
    durations = [5, 5, 3, 3]
    test_times = [0, 2.5, 5, 10, 13, 16, 20]
    for t in test_times:
        q_desired, q_dot_desired = multi_segment_trajectory(
            waypoints, durations, t
        )
        print("time:", t)
        print("joint angles:", np.rad2deg(q_desired))
        print("joint velocities:", q_dot_desired)
        print()
