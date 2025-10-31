"""
Data Plotting Tutorial
John Morrell, Tarnarmour@gmail.com
September 29 2021

This tutorial will show an example of how to:
1) Save data from python into a .csv or .mat file so that you can access with other data visualization programs (excel, matlab, etc)
2) Load data from a .csv or .mat file so that you can access the data we will get from the baxter lab
3) Plot data using Matplotlib
"""

"""
First we import needed modules. I'll be using the random and numpy libraries just to generate some fake data. The csv library
is used to save or load csv files, and the scipy.io library has some functions that let us save or load .mat files. Finally,
the matplotlib.pyplot library gives us lots of data plotting tools.
"""
import random
import numpy as np
import csv
from scipy.io import savemat, loadmat
import matplotlib.pyplot as plt

"""
I'm going to generate some random data for us to plot. In this case, we will have two data fields; t is the time, and x
is our measured data. We will have n values in each field.
"""
n = 10
t = np.linspace(0, n, n, False)
x = np.zeros_like(t)
for i in range(n):
    x[i] = random.randrange(int(t[i]/2), t[i]+1)

# print(t)  # Uncomment if you want to see what the data looks like
# print(x)

"""
Saving our data as a .mat file is very easy. We use the scipy.io.savemat function that we imported above, and all we need
to give it is the file name we want to save it as and a dictionary to save. This dictionary basically groups our data into
columns; in the example below I'm putting all the data in 't' into a column called 'time', and the data in 'x' into a column
called 'x_value'. Note that your column names have to be valid matlab variable names - no spaces in the name or weird symbols,
and no starting with a number. 'x_value' is fine but 'x value', 'x_value?', or '4_value' would all not work properly.

This file we are saving will show up in the same directory that we run this python script in. If we'd like to specify more
precisely where the file shows up you'd just have to give the whole file path; for example "c/users/John/Documents/matlab_data/test_file.mat"
"""
savemat('test_file.mat', mdict={'time': t, 'x_value': x})

"""
Now we'll save that same data as a csv file, which is a bit more complicated but really not too bad. The code below opens a file
named 'test_file.csv' with the file in 'write' mode. Then we make a csv.writer object and give it our opened file. We write
in our headers as the first row, then each row underneath that is just composed of our data. Just like last time, the file
location can be further specified by giving an exact file path.
"""
with open('test_file.csv', mode='w') as csvfile:
    csv_writer = csv.writer(csvfile)

    csv_writer.writerow(['time', 'x_value'])
    for i in range(n):
        csv_writer.writerow([t[i], x[i]])

"""
At this point, both of our files have been created. Now we're going to look at how to load those file into a python script. This
is what you'll want to do to get the data you create in the baxter lab into a python script to look at it. First, our .mat file.
To load it we simply call the scipy.io.loadmat function that we imported above and give it the file name. This will give us
a dictionary (a python object, basically a list indexed with strings instead of numbers) that contains our data and some 
file meta-data. To get our data, we just use the variable names that we saved the file with. Finally, since Matlab saves all
data as arrays with at least 2 dimensions, our data has ended up as a list within a list. Honestly this might not mess anything
up, but just to be safe I'm pulling the data out of the unnecessary outer list by indexing the first element of the data.
"""

mat_input = loadmat('test_file.mat')
t_from_matlab = mat_input['time'][0]
x_from_matlab = mat_input['x_value'][0]
# print(mat_input)  # Uncomment to see the whole dictionary

"""
Now we read in the csv file. Again this is a bit more complicated, but the code I've written below should make it pretty
easy to use. We open up the file we saved in read mode, then open up a csv.DictReader, which outputs each row of our data
as a dictionary. We make a new dictionary variable, give it the same header names as we read from the file, then read each
value from the file into it. By default, csv file data is read in as strings, so we are also converting it back into floats
"""
with open('test_file.csv', mode='r') as csvfile:
    csv_reader = csv.DictReader(csvfile)
    fields = []
    csv_input = {}
    for i in range(len(csv_reader.fieldnames)):
        fields.append(csv_reader.fieldnames[i])
        csv_input[fields[-1]] = []
    for row in csv_reader:
        for i in range(len(csv_reader.fieldnames)):
            csv_input[fields[i]].append(float(row[fields[i]]))

"""
Again, to get our data we just use the variable names that we saved the data in originally.
"""
# print(csv_input)  # Uncomment to see whole dictionary
t_from_csv = csv_input['time']
x_from_csv = csv_input['x_value']

"""
Now that we've loaded our data, we will plot it. Matplotlib.pyplot is a pretty popular plotting library that tries to emulate how
matlab handles its plotting and figure management; if you're familiar with plotting in matlab this should feel pretty 
similar.

There are several ways to make plots in matplotlib, I WILL ONLY BE SHOWING ONE WAY. If you look up some documentation, you
will probably find other ways to do the same things, feel free to use them. I prefer doing this in this particular way because
I find it helps me control more exactly what I'm putting onto each figure, if I want to plot multiple things at once.

We first need to make a figure and axis object. Think of a figure object as the window that pops up for us to plot on, and 
an axis object is like one particular graph on that window. We will make these objects using the subplots() function.
"""

fig, ax = plt.subplots()
"""
Subplots can be used to make multiple plots on one window, which can be very useful, but we will only be making a single
graph for now. The variable 'ax' holds a reference to the graph on our figure. To plot data on it, we just call it's "plot"
function and give it our x and y data. We can also give it some other properties like color, line type, etc.
"""

ax.plot(t, x, color='k', linestyle='-')  # k is the color black, and '-' is a solid line
"""
To plot another thing on this same graph, we just call plot again with other data.
"""
ax.plot(t_from_matlab, x_from_matlab, color='r', linestyle='--')  # red dashed line
ax.plot(t_from_csv, x_from_csv, color='b', marker='o') # blue circles instead of a line
"""
We can add data like a legend, axis labels, etc by using the functions I've shown below. This data can also be added by
interacting with the figure that we create.
"""
ax.legend(['Original Data', '.mat file data', '.csv file data'])
ax.set_xlabel('Number of years of grad school')
ax.set_ylabel("Number of ways to plot data that still aren't\n better than old fashioned excel plotting")
ax.set_title("Title: Our Data overlaps but trust me it's all there")

"""
One last hurdle, because up till now there weren't enough things to mess up. Matplotlib won't actually draw the plots 
until you call the "show" function. "Show" will display the plots and pause the program until you exit out of all the figures,
so you don't want this in the middle of your code. Leave it at the end.
"""
plt.show()

"""
Feel free to look up more info on any of this. Matplotlib in particular has a lot of stuff you can do with it, including
making polygons, adding text, changing colors, animating data, adding interactivity to plots, etc.
"""