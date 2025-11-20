#%%
from dynamics_key_hw08 import SerialArmDyn
import params_hw08 as P
import numpy as np
np.set_printoptions(precision=4,suppress=True)


# %% [markdown]
# # Problem 3, part a)

#%%

link_inertias = [np.array(P.link_inertia)]*3

arm = SerialArmDyn(P.dh,
                   jt=P.joint_types,
                   mass=P.link_masses,
                   r_com=P.r_i2com_i,
                   link_inertia=link_inertias)

# once implemented, you can call arm.rne and it should work.
tau, wrenches = arm.rne(P.q, P.qd, P.qdd, g=P.g_in_0)

print('joints torques are:\n', tau)

# %% [markdown]
# # Problem 3, part b)

M = np.zeros((arm.n, arm.n))

# calculating the mass matrix by iterating through RNE "n" times, and changing the location of the "1" entry in qdd
for i in range(arm.n):
    qdd = np.zeros((arm.n, ))
    qdd[i] = 1
    tau, _ = arm.rne(P.q, np.zeros((arm.n, )), qdd)
    M[:,i] = tau

print("generalized mass matrix is:\n", M)


# %% [markdown]
# # Problem 3, part c)
# %%

# finding C(q, q_dot)@q_dot by setting qdd = 0, (gravity is zero by default)
Cq_dot, _ = arm.rne(P.q, P.qd, np.zeros((arm.n,)))

print("Coriolis vector is:\n", Cq_dot)


G = arm.get_G(P.q, P.g_in_0)
print("gravity is:\n", G)
# %%
