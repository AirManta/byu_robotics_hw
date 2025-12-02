# %% [markdown] 
# # Homework 9

# %%
import dynamics_key_hw08 as dyn
from visualization import VizScene
from scipy.integrate import solve_ivp
from scipy.io import loadmat
import time
from matplotlib import pyplot as pl, rcParams
rcParams['figure.dpi'] = 500

import numpy as np
from numpy import pi
import sympy as sp



# %% [markdown]
# # Problem #1

# %%
# set up three link model 

# defining kinematic parameters for three-link planar robot
dh = [[0, 0, 0.2, 0],
     [0, 0, 0.2, 0],
     [0, 0, 0.2, 0]]

joint_type = ['r', 'r', 'r']

link_masses = [1, 0.5, 0.3]

# defining three different centers of mass, one for each link
r_coms = [np.array([-0.1, 0, 0]), 
          np.array([-0.1, 0, 0]), 
          np.array([-0.1, 0, 0])]

# all terms except Izz are zero because they don't matter in the 
# equations, Ixx, and Iyy are technically non-zero, we just don't 
# rotate about those axes so it doesn't matter. 
link_inertias = [np.diag([0, 0, 0.1]), 
                 np.diag([0, 0, 0.1]),  
                 np.diag([0, 0, 0.1])]

# the viscous friction coefficients for B*q_dot are:
B = np.diag([0.8, 0.3, 0.2]) 

# I don't like how gravity included here for E-L has a different sign than the one for RNE,
# this could be cleaned up in future semesters - Killpack
arm = dyn.SerialArmDyn(dh,
                    jt=joint_type,
                    mass=link_masses,
                    r_com=r_coms,
                    link_inertia=link_inertias)

# defining gravity as a global variable for simulation purposes
gravity = np.array([0, -9.81, 0])


# %% [markdown]
# part a) - calculate joint torques here using your RNE, or E-L equations

# %%
data = loadmat('desired_accel.mat')

t = data['t']
q = data['q']

# We need to calculate qd and qdd from the provided q vector.
# For this to work, I had to reshape "t", and tell the gradient
# function to only take the derivative with respect to the rows, 
# not the columns (i.e. axis=0).
qd = np.gradient(q, t.reshape(len(t),), axis=0)
qdd = np.gradient(qd, t.reshape(len(t),), axis=0)

# now we can calculate the torque at every time step with q, qd, and qdd
torque = np.zeros((len(t), arm.n))
for i in range(len(t)):
    M = arm.get_M(q[i,:])
    C_qd = arm.get_C(q[i,:], qd[i,:])
    G = arm.get_G(q[i,:], gravity).reshape(arm.n,)

    # calculate torque - note the friction term as specified in the hw description.
    torque[i, :] = M@qdd[i,:] + C_qd + G  + B@qd[i,:]


# now plottin the torque for every joint. 
pl.figure()
for i in range(arm.n):
    pl.subplot(arm.n, 1, i+1)
    pl.plot(t, torque[:,i])
    pl.ylabel('joint '+str(i+1))
pl.xlabel('time (s)')
pl.tight_layout()
pl.show()



# %% [markdown]
# part b) - perform numerical integration as specified in  problem statement

# %%
# these are simplified equations of motion (since we assume that motor torque = 0)
def robot_grav(t, x):

    # reassigning qd and q for clarity in equations below
    qd = x[0:arm.n]
    q = x[arm.n:]

    # find all parts needed to calculate qdd
    M = arm.get_M(q)
    C_qd = arm.get_C(q,qd)
    G = arm.get_G(q, gravity).reshape(arm.n,)
    B = np.diag([0.8, 0.3, 0.2])
    tau = np.zeros(arm.n,)

    # calclulating qdd:
    #   Both of these lines of code do the same thing, but the second one is about 5-10 times faster!
    # qdd = np.linalg.solve(M, (tau - C_qd - G - B@qd))
    qdd = np.linalg.inv(M) @ (tau - C_qd - G - B@qd)

    # now form and then fill x_dot to enable numerical integration.
    x_dot = np.zeros(2*arm.n)
    x_dot[0:arm.n] = qdd
    x_dot[arm.n:] = qd
    return x_dot

# this is the length of time we will simulate for
num_sec = 6
t = np.linspace(0, num_sec, num=100*num_sec)

# perform the numerical integration
sol = solve_ivp(fun=lambda t, x: robot_grav(t, x), t_span=[0,num_sec], t_eval=t, y0=np.zeros(arm.n*2))


# making an empty figure
fig = pl.figure()

# plotting the time vector "t" versus the solution vector for 
# the three joint positions, entry 3-6 in sol.y
pl.plot(sol.t, sol.y[arm.n:].T)
pl.ylabel('joint positions (rad)')
pl.xlabel('time (s)')
pl.title('three-link robot falling in gravity field')
pl.show()

# now show the actual robot being simulated in pyqtgraph, this will only 
# work if you have found the integration solution
viz = VizScene()
viz.add_arm(arm)

for i in range(len(sol.t)-1):
    viz.update(qs=[sol.y[arm.n:,i]])
    time.sleep(t[i+1]-t[i])
viz.close_viz()


# %% [markdown]
# # Problem 2 - implement 3 different types of control

# %%
# Define the dynamics function (x_dot = f(x,u)) for integration
# we can re-use this for any controller since we wrote it in terms 
# of "u" and included qdd_des, qd_des, and q_des.
def eom(t, x, u, qdd_des, qd_des, q_des):

    # again reassigning qd and q for clarity below. 
    qd = x[0:arm.n]
    q = x[arm.n:]

    M = arm.get_M(q)
    C_qd = arm.get_C(q,qd)
    G = arm.get_G(q, gravity).reshape(arm.n,)

    # adding some viscous friction for stability in numerical simulation
    B = np.diag([0.8, 0.3, 0.2])

    # this is calculating our motor torque given a general form
    # for our controller. Our controller may not use all of these
    # inputs, but it makes it so we don't have to change our EOM
    # again.
    tau = u(q, qd, qdd_des(t), qd_des(t), q_des(t))

    # calclulating qdd:
    #   Both of these lines of code do the same thing, but the second one is about 5-10 times faster!
    # qdd = np.linalg.inv(M) @ (tau - C_qd - G - B@qd)
    qdd = np.linalg.solve(M, (tau - C_qd - G - B@qd))

    # assignig and returning x_dot
    x_dot = np.zeros(2*arm.n)
    x_dot[0:arm.n] = qdd
    x_dot[arm.n:] = qd

    return x_dot

# we will define a desired q trajectory symbolically so that we can
# differentiate it to get qd and qdd desired. 
t = sp.symbols('t')
q_des_sp = sp.Matrix([sp.cos(2*sp.pi*t),
                   sp.cos(2*sp.pi*2*t),
                   sp.cos(2*sp.pi*3*t)])
qd_des_sp = q_des_sp.diff(t)
qdd_des_sp = qd_des_sp.diff(t)

# turn them into numpy functions so that they are faster and return
# the right data type.
q_des = sp.lambdify(t, q_des_sp, modules='numpy')
qd_des = sp.lambdify(t, qd_des_sp, modules='numpy')
qdd_des = sp.lambdify(t, qdd_des_sp, modules='numpy')



# %% [markdown]
# part a) PD control with gravity compensation

# %%
# this will be our input function "u" as defined in the EOM
def PD_control_and_G(q, qd, qdd_des, qd_des, q_des):
    # define the Kp and Kd gains 
    # we could raise the gains even higher, but that causes the torque to be
    # quite high compared to the average torques from the other controllers. 
    Kp = np.diag([400.0, 240, 80])
    Kd = np.diag([40.0, 24.0, 8.0])

    # in this case, we don't use qdd_des at all. 

    # calculate the applied torque from PD + gravity compensation
    # we have to reshape q_des and qd_des to keep numpy happy. 
    torque = Kp@(q_des.reshape(arm.n,)-q) \
        + Kd@(qd_des.reshape(arm.n,)- qd) \
        + arm.get_G(q, gravity).reshape(arm.n,)
    return torque 

# numerically integrate the effect of the PD controller with gravity compensation
num_sec = 6
time = np.linspace(0, num_sec, num=100*num_sec)
sol = solve_ivp(fun=lambda t, x: eom(t, x, PD_control_and_G, qdd_des, qd_des, q_des), t_span=[0,num_sec], t_eval=time, y0=np.array([0]*arm.n*2))

# this calculation was not required at all, but is useful to see how much torque
# we are requiring from this controller
torque = np.zeros((len(time), 3))
for i in range(len(time)):
    torque[i, :] = PD_control_and_G(sol.y[arm.n:,i], sol.y[0:arm.n, i], 
                                    qdd_des(time[i]), qd_des(time[i]), q_des(time[i]))

# now plot the joint positions over time compared to the commanded.
pl.figure()
for i in range(arm.n):
    pl.subplot(arm.n, 1, i+1)
    pl.plot(sol.t, sol.y[arm.n+i,:].T, label='actual')
    pl.plot(sol.t, q_des(time)[i,:].T, '--', label='commanded')
    pl.legend()
    pl.ylabel('joint '+str(i+1))
pl.xlabel('time (s)')
pl.suptitle('PD + G control')
pl.tight_layout()
pl.subplots_adjust(top=0.88)
pl.show()

# and plot the applied torque. 
pl.figure()
for i in range(arm.n):
    pl.subplot(arm.n, 1, i+1)
    pl.plot(sol.t, torque[:,i])
    pl.ylabel(r'$\tau_'+str(i+1)+'$')
pl.xlabel('time (s)')
pl.suptitle('joint torque')
pl.tight_layout()
pl.subplots_adjust(top=0.88)
pl.show()


# %% [markdown]
# part b) PD control with feedforward

# %%

# this will be our input function "u" in the EOM
def PD_control_and_feedforward(q, qd, qdd_des, qd_des, q_des):
    # define the Kp and Kd gains, and friction
    Kp = np.diag([100.0, 60, 20])
    Kd = np.diag([10.0, 6.0, 2.0])
    B = np.diag([0.8, 0.3, 0.2])

    # reshaping all q_des, qd_des, etc. for simplicity since we use them
    # multiple times.
    q_des = q_des.reshape(arm.n,)
    qd_des = qd_des.reshape(arm.n,)
    qdd_des = qdd_des.reshape(arm.n,)

    # calculate the applied torque from PD + gravity compensation
    PD_torque = Kp@(q_des-q) \
            + Kd@(qd_des- qd)
    
    # calculate the feedforward torque
    FF_torque = arm.get_M(q_des) @ qdd_des \
                + arm.get_C(q_des, qd_des) \
                + arm.get_G(q, gravity).reshape(arm.n,) \
                + B@qd_des

    return PD_torque + FF_torque 

# numerically integrate (or simulate) using this feedforward controller now. 
sol = solve_ivp(fun=lambda t, x: eom(t, x, PD_control_and_feedforward, qdd_des, qd_des, q_des), t_span=[0,num_sec], t_eval=time, y0=np.array([0]*arm.n*2))

# this was not required at all, but is useful to see how much torque
# we are requiring from this controller as well 
torque = np.zeros((len(time), 3))
for i in range(len(time)):
    torque[i, :] = PD_control_and_feedforward(sol.y[arm.n:,i], sol.y[0:arm.n, i], 
                                    qdd_des(time[i]), qd_des(time[i]), q_des(time[i]))

# plot the joint positions versus commanded as well as the torques at each joint.
pl.figure()
for i in range(arm.n):
    pl.subplot(arm.n, 1, i+1)
    pl.plot(sol.t, sol.y[arm.n+i,:].T, label='actual')
    pl.plot(sol.t, q_des(time)[i,:].T, '--', label='commanded')
    pl.legend()
    pl.ylabel('joint '+str(i+1))
pl.xlabel('time (s)')
pl.suptitle('PD + Feedforward control')
pl.tight_layout()
pl.subplots_adjust(top=0.88)
pl.show()

pl.figure()
for i in range(arm.n):
    pl.subplot(arm.n, 1, i+1)
    pl.plot(sol.t, torque[:,i])
    pl.ylabel(r'$\tau_'+str(i+1)+'$')
pl.xlabel('time (s)')
pl.suptitle('joint torque')
pl.tight_layout()
pl.subplots_adjust(top=0.88)
pl.show()



# %% [markdown]
# part c) PD control with computed torque

# %%

# this will be our input function "u" in the EOM
def PD_control_and_computed_torque(q, qd, qdd_des, qd_des, q_des):
    # define the Kp and Kd gains
    # These can all be the same because we can
    # treat the system as a decoupled set of n, 
    # 2nd-order systems. 
    Kp = np.diag([2000.0, 2000, 2000])
    Kd = np.diag([100.0, 100, 100])
    
    B = np.diag([0.8, 0.3, 0.2])


    q_des = q_des.reshape(arm.n,)
    qd_des = qd_des.reshape(arm.n,)
    qdd_des = qdd_des.reshape(arm.n,)

    # calculate the applied torque from PD + computed torque
    torque = arm.get_M(q) @ (qdd_des \
                        + Kp@(q_des-q) \
                        + Kd@(qd_des- qd) \
                        + arm.get_C(q_des, qd_des) \
                        + arm.get_G(q_des, gravity).reshape(arm.n,) \
                        + B@qd_des)

    return torque

# perform numerical integration
sol = solve_ivp(fun=lambda t, x: eom(t, x, PD_control_and_computed_torque, qdd_des, qd_des, q_des), t_span=[0,num_sec], t_eval=time, y0=np.array([0]*arm.n*2))


# again, it's useful to see how much torque we are requiring from this controller
torque = np.zeros((len(time), 3))
for i in range(len(time)):
    torque[i, :] = PD_control_and_feedforward(sol.y[arm.n:,i], sol.y[0:arm.n, i], 
                                    qdd_des(time[i]), qd_des(time[i]), q_des(time[i]))

# plotting the results
pl.figure()
for i in range(arm.n):
    pl.subplot(arm.n, 1, i+1)
    pl.plot(sol.t, sol.y[arm.n+i,:].T, label='actual')
    pl.plot(sol.t, q_des(time)[i,:].T, '--', label='commanded')
    pl.legend()
    pl.ylabel('joint '+str(i+1))
pl.xlabel('time (s)')
pl.suptitle('PD + Computed torque control')
pl.tight_layout()
pl.subplots_adjust(top=0.88)
pl.show()

pl.figure()
for i in range(arm.n):
    pl.subplot(arm.n, 1, i+1)
    pl.plot(sol.t, torque[:,i])
    pl.ylabel(r'$\tau_'+str(i+1)+'$')
pl.xlabel('time (s)')
pl.suptitle('joint torque')
pl.tight_layout()
pl.subplots_adjust(top=0.88)
pl.show()


# %% [markdown]
# # Problem 3 - add noise to arm model and re-simulate

# Below, we start by defining a new arm with random noise added to the mass and COM location. 
# Then the code is almost identical, except we use arm\_model in each controller instead
# of the original arm. This code could be cleaner if our controller just took "arm" as
# an argument, but I did not do that this time. 

# %%
percent_err = 0.10
link_masses = [np.random.uniform(low = link_masses[0]*(1-percent_err), high = link_masses[0]*(1+percent_err)),
               np.random.uniform(low = link_masses[1]*(1-percent_err), high = link_masses[1]*(1+percent_err)),
               np.random.uniform(low = link_masses[2]*(1-percent_err), high = link_masses[2]*(1+percent_err))]

# defining three different centers of mass, one for each link
r_coms = [np.array([np.random.uniform(low = -0.1*(1+percent_err), high = -0.1*(1-percent_err)), 0, 0]), 
          np.array([np.random.uniform(low = -0.1*(1+percent_err), high = -0.1*(1-percent_err)), 0, 0]),
          np.array([np.random.uniform(low = -0.1*(1+percent_err), high = -0.1*(1-percent_err)), 0, 0])]

# all terms except Izz are zero because they don't matter in the 
# equations, Ixx, and Iyy are technically non-zero, we just don't 
# rotate about those axes so it doesn't matter. 
link_inertias = [np.diag([0, 0, 0.1]), 
                 np.diag([0, 0, 0.1]), 
                 np.diag([0, 0, 0.1])]

# this represents our model of the arm, which will be different than the 
# dynamics of the real robot arm. We'll use "arm" to simulate and 
# "arm_model" for control. 
arm_model = dyn.SerialArmDyn(dh,
                        jt=joint_type,
                        mass=link_masses,
                        r_com=r_coms,
                        link_inertia=link_inertias)

# %%
# defining our PD controller + G to use arm_model
def PD_control_and_G(q, qd, qdd_des, qd_des, q_des):
    # define the Kp and Kd gains
    Kp = np.diag([400.0, 240, 80])
    Kd = np.diag([40.0, 24.0, 8.0])

    # calculate the applied torque from PD + gravity compensation
    torque = Kp@(q_des.reshape(arm_model.n,)-q) \
        + Kd@(qd_des.reshape(arm_model.n,)- qd) \
        + arm_model.get_G(q, gravity).reshape(arm_model.n,)
    return torque 

# numerically integrating again 
sol = solve_ivp(fun=lambda t, x: eom(t, x, PD_control_and_G, qdd_des, qd_des, q_des), t_span=[0,10], t_eval=time, y0=np.array([0]*arm.n*2))

# plotting the results in terms of joint positions. 
pl.figure()
for i in range(arm.n):
    pl.subplot(arm.n, 1, i+1)
    pl.plot(sol.t, sol.y[arm.n+i,:].T, label='actual')
    pl.plot(sol.t, q_des(time)[i,:].T, '--', label='commanded')
    pl.legend()
    pl.ylabel('joint '+str(i+1))
pl.xlabel('time (s)')
pl.suptitle('PD + G control with 10% error')
pl.tight_layout()
pl.subplots_adjust(top=0.88)
pl.show()

# defining our PD controller + computed torque to use arm_model
def PD_control_and_computed_torque(q, qd, qdd_des, qd_des, q_des):
    # These can all be the same because we can
    # treat the system as a decoupled set of n, 
    # 2nd-order systems. 
    Kp = np.diag([2000.0, 2000, 2000])
    Kd = np.diag([100.0, 100, 100])

    B = np.diag([0.8, 0.3, 0.2])

    q_des = q_des.reshape(arm_model.n,)
    qd_des = qd_des.reshape(arm_model.n,)
    qdd_des = qdd_des.reshape(arm_model.n,)

    # calculate the applied torque from PD + computed torque
    torque = arm_model.get_M(q) @ (qdd_des \
                        + Kp@(q_des-q) \
                        + Kd@(qd_des- qd) \
                        + arm_model.get_C(q_des, qd_des) \
                        + arm_model.get_G(q_des, gravity).reshape(arm_model.n,) \
                        + B@qd_des)

    return torque

# numerically integrating
sol = solve_ivp(fun=lambda t, x: eom(t, x, PD_control_and_computed_torque, qdd_des, qd_des, q_des), t_span=[0,num_sec], t_eval=time, y0=np.array([0]*arm.n*2))

# plotting results
pl.figure()
for i in range(arm.n):
    pl.subplot(arm.n, 1, i+1)
    pl.plot(sol.t, sol.y[arm.n+i,:].T, label='actual')
    pl.plot(sol.t, q_des(time)[i,:].T, '--', label='commanded')
    pl.legend()
    pl.ylabel('joint '+str(i+1))
pl.xlabel('time (s)')
pl.suptitle('PD + Computed torque control with 10% error')
pl.tight_layout()
pl.subplots_adjust(top=0.88)
pl.show()


# %%