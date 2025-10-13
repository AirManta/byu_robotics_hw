# HW 06 Problem 01
import kinematics as kin
from visualization import VizScene
import numpy as np
import time
np.set_printoptions(precision=4, suppress=True)

# Problem 1:
# Write code to calculate the Jacobian for the 2-link manipulator shown below, assuming each link length is 1. 

#defining two joint angles in part (a)
q_set1 = [0,np.pi/4]
q_set2 = [0,np.pi/2]
q_set3 = [np.pi/4,np.pi/4]
q_set4 = [0,0]
q_set5 = [0,0]

dh1 = [[0, 0, 1.0, -np.pi/2.0],
      [0, 0, 1.0, 0]]

jt_types = ['r', 'r']

arm = kin.SerialArm(dh1, jt=jt_types)

# calculating the different jacobians for the various joint configurations. 
J1 = arm.jacob(q_set1)
J2 = arm.jacob(q_set2)
J3 = arm.jacob(q_set3)
J4 = arm.jacob(q_set4)
J5 = arm.jacob(q_set5)

J1_T = np.transpose(J1)
J2_T = np.transpose(J2)
J3_T = np.transpose(J3)
J4_T = np.transpose(J4)
J5_T = np.transpose(J5)

W1 = -(np.array([-1,0,0,0,0,0]))
W2 = -(np.array([-1,0,0,0,0,0]))
W3 = -(np.array([-1,-1,0,0,0,0]))
W4 = -(np.array([0,0,1,0,0,0]))
W5 = -(np.array([1,0,0,0,0,0]))

"""
T_1 = J1_T @ W1
print(T_1)
T_2 = J2_T @ W2
print(T_2)
T_3 = J3_T @ W3
print(T_3)
T_4 = J4_T @ W4
print(T_4)
T_5 = J5_T @ W5
print(T_5)
"""

"""
print()
print(J1_T)
print()
print(J2_T)
print()
print(J3_T)
print()
print(J4_T)
print()
print(J5_T)
print()
"""


# Problem 2
dh2 = [[0,0.2,0,-np.pi/2],
       [0,0,0.2,0],
       [np.pi/2,0,0,np.pi/2],
       [np.pi/2,0.4,0,-np.pi/2],
       [0,0,0,np.pi/2],
       [0,0.4,0,0]]

jt_types2 = ['r','r','r','r','r','r']

arm2 = kin.SerialArm(dh2, jt=jt_types2)

"""
viz = VizScene()
viz.add_arm(arm2)
q=[0,0,0,0,0,0]
viz.update(qs=[q])
#viz.hold()

goal = [0.1,0.1,0.1]
viz.add_marker(goal)
q_new = [0,0,-np.pi/2,0,-np.pi/2,0]
goal_new = [0.2,-0.4,0.8]
viz.update(qs=[q_new], poss=[goal_new])
viz.hold()
"""


# Problem 3:
q1_3 = [0,0,0,0,0,0]
q2_3 = [np.pi/4, np.pi/4, np.pi/4, np.pi/4, np.pi/4, np.pi/4]

target1 = [-0.149, 0.364, 1.03]
target2 = [-0.171, -0.682, -0.192]
target3 = [0.822, -0.1878, 0.533]
target4 = [-0.336, 0.095, 0.931]
target5 = [0.335, 0.368, 0.88]

K = 0.1*np.eye(3)

# Use Damped pseudo-inverse method to find a inverse kinematics solution for the 5 targets starting from q1_3 and q2_3
#arm = kin.SerialArm(dh2, jt=jt_types2)
#q_f, e_f, i, iter_f = arm.ik_position(target1, q1_3, method='pinv', debug=True, max_iter=20, K=np.array([0.1]))

#arm = kin.SerialArm(dh2, jt=jt_types2)
#q_f, e_f, i, iter_f = arm.ik_position(target2, q2_3, method='pinv', debug=True, max_iter=20, K=K)

#print(q_f, e_f, i, iter_f)
#print("For the Pseudo-inverse method:")
#print(f"q final: {q_f}")
#print(f"error final: {e_f}")
#print(f"iterations: {i}")
#print(f"iterations left: {iter_f}")

# Use the Jacobian transpose method to find an inverse kinematics solution for the 5 targets starting from q1_3 and q2_3
#arm = kin.SerialArm(dh2, jt=jt_types2)
#K = 0.1*np.eye(3)
#q_f, e_f, i, iter_f = arm.ik_position(target1, q1_3, method='J_T', debug=True, max_iter=20, K=K)

arm = kin.SerialArm(dh2, jt=jt_types2)
q_f, e_f, i, iter_f = arm.ik_position(target2, q2_3, method='J_T', debug=True, max_iter=100, K=K)

print("For the Jacobian Transpose method:")
print(f"q final: {q_f}")
print(f"error final: {e_f}")
print(f"iterations: {i}")
print(f"iterations left: {iter_f}")

# Compare the solutions between the IK algorithms and the configuration that gave you the original position.