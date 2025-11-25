## The template python file for hw09 can be a bit confusing.
## Please feel free to only use whatever makes sense to you and
## delete the rest if you don't find it helpful.

# %% [markdown]
# # Homework 9

# %%
import dynamics_key_hw08 as dyn
from visualization import VizScene
from scipy.integrate import solve_ivp
from scipy.io import loadmat
from matplotlib import pyplot as pl

import numpy as np


# %% [markdown]
# # Problem #1

# %%
# set up model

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
B = np.diag([0.8, 0.3, 0.2])  # but you will need to either include
                              # these in your dynamic arm constructor,
                              # or just use them as a global variable
                              # in your EOM function for numerical
                              # integration.


# my assumption is that you are using your RNE dynamics
arm = dyn.SerialArmDyn(dh,
                       jt=joint_type,
                       mass=link_masses,
                       r_com=r_coms,
                       link_inertia=link_inertias)


# %% [markdown]
# part a) - calculate joint torques here using your RNE, or E-L equations
# %%
data = loadmat('desired_accel.mat')

t = data['t'].squeeze() # remove singleton dimensions
q = data['q'] # probably want to figure out shape of this, relates to axis of np.gradient

# Error check for t 
#print("Type of t:", type(t))
#print("Shape of t:", getattr(t, "shape", "no shape"))

# TODO you will need to take the derivative of q to get qd and qdd,
# you can use np.gradient with q and the time vector "t" but you will need
# to specify the axis (0 or 1) that you are taking the gradient along,
# e.g. np.gradient(q, t, axis=)
qd = np.gradient(q, t, axis=0)
qdd =np.gradient(qd, t, axis=0)

# TODO - calc torques for every time step given q, qd, qdd
torque = []
for i in range(len(t)):
    tau, _ = arm.rne(q[i,:], qd[i,:], qdd[i,:], g=np.array([0, -9.81, 0]))
    torque.append(tau)

torque = np.array(torque)
print("Calculated torque shape:", torque.shape)

# Check for error in torque 
print("Type of torque:", type(torque))
print("Shape of torque:", getattr(torque, "shape", "no shape"))

# If you have a vector of all torques called "torque",
# you can use the following code to plot:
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
    x_dot = np.zeros(2*arm.n)

    # TODO - define your EOM function here (that returns x_dot)
    q  = x[0:arm.n]
    qd = x[arm.n:2*arm.n]    # extract qd from state vector   
    # calculate C and G
    tau_cg, _ = arm.rne(q, qd, np.zeros(arm.n), g=np.array([0, -9.81, 0]))

    # calculate inertia matrix
    I = np.array([link_inertias[i][2,2] for i in range(arm.n)])  # extract Izz for each link

    # calculate qdd
    qdd = tau_cg / I

    # populate x_dot
    x_dot[0:arm.n] = qd
    x_dot[arm.n:] = qdd

    return x_dot 

# TODO - perform numerical integration here using "solve_ivp".
# When finished, you can use the plotting code below to help you.
q0 = q[0]
qd0 = qd[0]
x0 = np.hstack((q0, qd0))  
t_span = (t[0], t[-1])
sol = solve_ivp(robot_grav, t_span, x0, t_eval=t)

## NOTE: In all of the plotting code below, I assume x = [qd, q]. If you used
## x = [q, qd], you will need to change the indexing in the plotting code below.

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
# %%
# visualizing the robot acting under gravity
viz = VizScene()
viz.add_arm(arm)

for i in range(len(sol.t)-1):
    viz.update(qs=[sol.y[arm.n:,i]])
    viz.hold(t[i+1]-t[i])
viz.close_viz()


# %% [markdown]
# # Problem #2

# Define the dynamics function (x_dot = f(x,u)) for integration
def eom(t, x, u, qdd_des, qd_des, q_des):
    x_dot = np.zeros(2*arm.n)

    q  = x[0:arm.n]
    qd = x[arm.n:2*arm.n] 
    # TODO - calculate torque from a controller function (as in demo for one DoF)
    #      - then calculate qdd from that applied torque and other torques (C and G)

    # calculate C and G
    tau_cg, _ = arm.rne(q, qd, np.zeros(arm.n), g=np.array([0, -9.81, 0]))

    
    # calculate qdd 
    tau_control = u(t, q, qd, q_des(t), qd_des(t), qdd_des(t))
    I = np.array([link_inertias[i][2,2] for i in range(arm.n)])  # extract Izz for each link
    qdd = (tau_control - tau_cg) / I

    print("qdd shape:", np.shape(qdd))

    # populate x_dot
    x_dot[0:arm.n] = qd
    x_dot[arm.n:] = qdd


    return x_dot

# define controller function below

def pd_g_control(t, q, qd, q_des, qd_des, qdd_des):
    Kp = np.array([10, 10, 10])  # proportional gains
    Kd = np.array([2, 2, 2])     # derivative gains

    # Ensure that all inputs are numpy arrays
    q = np.array(q).flatten()
    qd = np.array(qd).flatten()
    q_des = np.array(q_des).flatten()
    qd_des = np.array(qd_des).flatten()
    qdd_des = np.array(qdd_des).flatten()

    # PD control law
    tau = Kp * (q_des - q) + Kd * (qd_des - qd)
    # Optionally add feedforward desired acceleration
    tau += np.array(qdd_des)
    print("Control torque shape:", np.shape(tau))
    return tau


# you can define any q_des, qd_des, and qdd_des you want, but feel free to use this
# code below if it makes sense to you. I'm just defining q as a function of time
# and then taking the symbolic derivative.
import sympy as sp

t = sp.symbols('t')
q_des_sp = sp.Matrix([sp.cos(2*sp.pi*t),
                      sp.cos(2*sp.pi*2*t),
                      sp.cos(2*sp.pi*3*t)])
qd_des_sp = q_des_sp.diff(t)
qdd_des_sp = qd_des_sp.diff(t)

# turn them into numpy functions so that they are faster and return
# the right data type. Now we can call these functions at any time "t"
# in the "eom" function.
q_des = sp.lambdify(t, q_des_sp, modules='numpy')
qd_des = sp.lambdify(t, qd_des_sp, modules='numpy')
qdd_des = sp.lambdify(t, qdd_des_sp, modules='numpy')

# %%
# TODO define three different control functions and numerically integrate for each one.
# If "sol" is output from simulation, plotting can look something like this:

y0=np.hstack((q_des(0).flatten(), qd_des(0).flatten()))
print("y0 shape:", np.shape(y0))

num_sec = 10
time = np.linspace(0, num_sec, num=100*num_sec)
sol = solve_ivp(lambda t, x: eom(t, x, pd_g_control, qdd_des, qd_des, q_des),
                (time[0], time[-1]), y0, t_eval=time)

pl.figure()
title = "PD + G control"
for i in range(arm.n):
    pl.subplot(arm.n, 1, i+1)
    pl.plot(sol.t, sol.y[arm.n+i,:].T, label='actual')
    pl.plot(sol.t, q_des(time)[i,:].T, '--', label='commanded')
    pl.legend()
    pl.ylabel('joint '+str(i+1))
pl.xlabel('time (s)')
pl.suptitle(title)
pl.tight_layout()
pl.subplots_adjust(top=0.88)
pl.show()

# %% [markdown]
# # Problem #3

# If we make a "new" arm object, and call it a different variable name, we can use it
# for control, while we simulate with the original model (or vice versa). Here's a way
# to add some noise to our parameters:
percent_err = 0.10

# masses of each link with some error.
link_masses = [np.random.uniform(low = link_masses[0]*(1-percent_err), high = link_masses[0]*(1+percent_err)),
               np.random.uniform(low = link_masses[1]*(1-percent_err), high = link_masses[1]*(1+percent_err)),
               np.random.uniform(low = link_masses[2]*(1-percent_err), high = link_masses[2]*(1+percent_err))]

# defining three different centers of mass, one for each link
r_coms = [np.array([np.random.uniform(low = -0.1*(1+percent_err), high = -0.1*(1-percent_err)), 0, 0]),
          np.array([np.random.uniform(low = -0.1*(1+percent_err), high = -0.1*(1-percent_err)), 0, 0]),
          np.array([np.random.uniform(low = -0.1*(1+percent_err), high = -0.1*(1-percent_err)), 0, 0])]



# %%
