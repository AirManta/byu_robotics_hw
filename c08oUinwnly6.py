# %% [markdown]
# # Midterm 2025
# * Copy this file to your homework workspace to have access to your other kinematic and visualization functions

# %%
# To test your setup, after defining the robot arm as described below, (but nothing else)
# you can run this file directly to make sure it is plotting the arm, obstacle, and goal 
# as expected. 

import kinematics as kin  #this is your kinematics file that you've been developing all along
from visualization import VizScene #this is the visualization file you've been using for homework
import time
import numpy as np
from kinematics import SerialArm


# Define your kinematics and an "arm" variable here using DH parameters so they
# are global variables that are available in your function below:

dh = [[np.pi/2.0, 4.0, 0, 0],
      [0, 4.0, 0, -np.pi/2.0],
      [np.pi/3.0, 0, 4, 0],
      [np.pi/2.0, 0, 0, np.pi/2.0],
      [0, 4.0, 0, np.pi/2.0],
      [5*np.pi/6.0, 0, 4.0, 0]]
arm = kin.SerialArm(dh)
SA_instance = SerialArm(dh)


# let's also plot robot to make sure it matches what we think it should
# (this will look mostly like the pictures on part 1 if your DH parameters
# are correct)
viz_check = VizScene()
viz_check.add_arm(arm, joint_colors=[np.array([0.95, 0.13, 0.13, 1])]*arm.n)
viz_check.update(qs = [[0, 0, 0, 0, 0, 0]])
viz_check.hold()

"""
This was for testing purposes, and ultimately wasn't used.
q_a = [np.pi/2.0, 0]
q_b = [0, -np.pi/2.0]
q_c = [np.pi/3.0, 0]
q_d = [np.pi/2.0, np.pi/2.0]
q_e = [0, np.pi/2.0]
q_f = [5*np.pi/6.0,0]
q_init = [q_a, q_b, q_c, q_d, q_e, q_f]
"""

def compute_robot_path(q_init, goal, obst_location, obst_radius):
      # this can be similar to your IK solution for HW 6, but will require modifications
      # to make sure you avoid the obstacle as well.

      # "q_s" is an empty list that we'll use to return our solutions so they can be plotted.
      # Unlike with IK where all we are interested in is the last joint angle, here we are
      # interested in the intermediate angles as they define a path that avoids the obstacle. 

      if isinstance(q_init, np.ndarray):
            q = q_init
      elif q_init == None:
            q = np.array([0.0]*kin.SerialArm.n)
      elif isinstance(q_init, list):
            q = np.array(q_init)
      else:
            raise TypeError("Invlid type for initial joint positions q_init")
      

      goal_distance = np.linalg.norm(goal)

      obst_location_distance = np.linalg.norm(obst_location)

      def get_error_goal(q):
             cur_position = SA_instance.fk(q)[0:3, 3]
             e_goal = goal - cur_position
             return e_goal
      
      def get_error_obst_location(q_init):
             cur_position = SA_instance.fk(q)[0:3, 3]
             e_obst = obst_location - cur_position
             return e_obst

      e_goal = get_error_goal(q)
      e_obst = get_error_obst_location(q)
      tol = float=1e-4

      iters = 0
      max_iter = 1000
      method = 'pinv' 
      K = 0.1*np.eye(3)

      def get_q_dot(q,e):
            kd = 0.001
            J = SA_instance.jacob(q)[0:3,:]
            if method == 'J_T':
                q_dot = J.T @ K @ e 
            elif method == 'pinv':
                q_dot = J.T @ np.linalg.inv(J @ J.T + kd**2 * np.eye(3)) @ e
            return q_dot
      
      debug = False # Set this to True if debugging the code or while loop
      debug_step = False
      from visualization import VizScene
      viz = VizScene()
      viz.add_arm(arm)
      viz.add_marker(goal)

      q_s = []

      while  np.linalg.norm(e_goal) > tol and iters < max_iter:# set your stopping criteria here
      #     TODO fill this out with your path planning method
            iters += 1

            q =  q + get_q_dot(q,e_goal)
            e_goal = get_error_goal(q)
            print(f"Error to goal is: {e_goal}")

            q_wrong_way = q + get_q_dot(q,e_obst)
            e_obst = get_error_obst_location(q)
            print(f"Error to obstacle is: {e_obst}")

            # Here is where I got stuck trying to implement the RRT planning method. 
            # Here's what I landed on for my pseudo-code, but I couldn't find a way to implement it.
            # generate random angles for q 
            # compare those to the error to the goal and the distance/error to the obstacle 
            # if the angles are not closer to the obstacle and are closer to the goal, append to q_s[]
            # and if the angles are within the limits of our tolerance (tol) then end the while loop

            """
            if e_goal < e_obst:
                  q = q 

            elif e_obst < e_goal:
                  q = -q_wrong_way
            """

          #  if q != q_wrong_way:
           #       q_s.append(q)
            
            #print(f"{q}") # For debugging purposes 

            if debug:
                                
                viz.update(qs=[q], poss=[goal])
                viz.add_obstacle(obst_position, rad=obst_rad)

                if debug_step:
                    viz.hold(2)
                else:
                    viz.update()
            

            q_s.append(q)

      # viz.hold() # This was to be used if debug was set to True
      return q_s

if __name__ == "__main__":

      # if your function works, this code should show the goal, the obstacle, and your robot moving towards the goal.
      # Please remember that to test your function, I will change the values below to see if the algorithm still works.
      q_0 = [0, 0, 0, 0, 0, 0]
      goal = [0, 2, 4]
      obst_position = [0, 3, 2]
      obst_rad = 1.0

      q_ik_slns = compute_robot_path(q_0, goal, obst_position, obst_rad)


      # if you just want to check if you have your code set up and arm defined correctly, you can uncomment the next three lines 
      # and run this file using either vs code or the terminal (and running "python3 midterm_2025.py"). None of the next three 
      # lines are needed for your solution, they may just help you check your visualization before you get going. It will just 
      # display 100 different random sets of joint angles as well as the goal and obstacle.

      # import numpy as np
      # q_ik_slns = np.random.uniform(size=(100,4))
      # q_ik_slns = q_ik_slns.tolist()


      # depending on how you store q_ik_slns inside your function, you may need to change this for loop
      # definition. However if you store q as I've done above, this should work directly.
      viz = VizScene()
      viz.add_arm(arm, joint_colors=[np.array([0.95, 0.13, 0.13, 1])]*arm.n)
      viz.add_marker(goal, radius=0.1)
      viz.add_obstacle(obst_position, rad=obst_rad)
      for q in q_ik_slns:
            viz.update(qs=[q])

            # if your step in q is very small, you can shrink this time, or remove it completely to speed up your animation
            time.sleep(0.005)

# %%
