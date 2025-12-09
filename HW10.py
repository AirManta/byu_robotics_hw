import numpy as np 

# Question 1 part b (i)
I_1 = np.array([[0.089, 0, 0],
               [0, 0.089, 0],
               [0, 0, 0.0104]])

R2_0 = np.array([[1, 0, 0],
               [0, 0, -1],
               [0, 1, 0]])

R3_0 = np.array([[0, -1, 0],
               [1, 0, 0],
               [0, 0, 1]])

I_2 = R2_0 @ I_1 @ R2_0.T

I_3 = R3_0 @ I_2 @ R3_0.T

#print("I_2:", I_2)
#print("I_3:", I_3)

# Question 1 part b (ii)
m = 1
Jv1_com = np.array([[0,0,0],
                    [0,0,0],
                    [1,0,0]])
Jv2_com = np.array([[0,0,0],
                    [0,1,0],
                    [1,0,0]])
Jv3_com = np.array([[0,0,1],
                    [0,1,0],
                    [1,0,0]])

M = (m * Jv1_com.T @ Jv1_com) + (m * Jv2_com.T @ Jv2_com) + (m * Jv3_com.T @ Jv3_com)
print("M is:", M)