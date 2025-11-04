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
T_tool_6 = np.array([[0,0,1,0],
        [0,1,0,0],
        [-1,0,0,0.2],
        [0,0,0,1]])


# Define joint types and initial joint angles
jt = ['r','r','r','r','r','r']

q = np.array([0,0,0,0,0,0])

# Define the arm
arm = kin.SerialArm(dh=dh_parameters, jt = jt)

# Calculate the Jacobian in the base frame 
J = arm.jacob(q=q)


R = np.zeros((3,3))
p = np.array([0,0,0])

R[0:3,0:3] = T_tool_6[0:3,0:3]
p[0:3,3] = T_tool_6[0:3,3]

Z = arm.Z_shift(R=R.T, p=p, q=q, p_frame= 'i')

J_new = Z @ J
print(J_new)
