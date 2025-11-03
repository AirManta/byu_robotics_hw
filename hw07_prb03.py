# Part B
import numpy as np
import kinematics_key_hw06 as kin

# Calculating the Jacobian for 2-link manipulator in the end effector frame
a_1 = 1
a_2 = 1

# Calculate the Jacobian by transforming the original Geometric Jacobian

dh_parameters = [[0, 0, a_1, -np.pi/2.0],
      [0, 0, a_2, 0],
      [0,0,0,0]]  

# Define arm and joint angles

arm = kin.SerialArm(dh=dh_parameters, jt = ['r', 'r', 'r'])

q = np.array([0,0])

# Calculate the Jacobian in the base frame 

J = kin.SerialArm.jacob(q=q)

# Define a function to transform the Jacobian to the end effector frame for the two-link manipulator

def jacob_transforms(J):
    R = np.zeros((6,6))
    R_0_2 = np.array([[0,0,0],
                      [0,0,-1],
                      [0,0,0]])
    R[0:3,0:3] = R_0_2
    R[3:6,3:6] = R_0_2
    J = R @ J

    return J 

# Calculate the Jacobian in the end effector frame

J_transformed_ee_frame = jacob_transforms(J)
print("Jacobian in end effector frame:\n", J_transformed_ee_frame)


