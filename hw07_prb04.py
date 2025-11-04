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

# transform of frame n in base
Tn_in_0 = arm.fk(q)             
Rn = Tn_in_0[0:3, 0:3]
pn = Tn_in_0[0:3, 3]

# tool expressed in frame n (from T_tool_6)
R_tool_in_n = T_tool_6[0:3, 0:3]
p_tool_in_n = T_tool_6[0:3, 3]

# rotation of tool in base and vector from end-effector origin to tool origin in base
R_tool_in_0 = Rn @ R_tool_in_n
p_shift = Rn @ p_tool_in_n    # vector from frame-n origin to tool origin, expressed in base

# build Z and get Jacobian at tool origin expressed in tool frame
Z = arm.Z_shift(R=R_tool_in_0.T, p=p_shift, p_frame='i')
J_tool = Z @ J

print(J_tool.round(3))
