# Problem 4 for HW07
import numpy as np
import kinematics as kin

# Define DH parameters for the 6-DOF robot arm
dh_parameters = [
    [0, 0, 0, np.pi/2.0],
    [0, 0, 0.4318, 0],
    [0, 0.15, 0.02, -np.pi/2.0],
    [0, 0.4318, 0, np.pi/2.0],
    [0,0,0,-np.pi/2.0],
    [0, 0.4, 0, 0]]  

# Define tool transformation matrix
T_tool_6 = [[0,0,1,0],
        [0,1,0,0],
        [-1,0,0,0.2],
        [0,0,0,1]]


# Define joint types and initial joint angles
jt = ['r','r','r','r','r','r']

q = np.array([0,0,0,0,0,0])

# Define the arm
arm = kin.SerialArm(dh=dh_parameters, jt = jt)

R = np.zeros((3,3))

R = 
p = 

Z = arm.Z_shift(R=R, p=p, q=q, p_frame= 'j')


