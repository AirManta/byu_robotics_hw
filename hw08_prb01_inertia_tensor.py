import sympy as sp 

# Define values and lengths of Rectangular Solid
x = sp.symbols("a")
y = sp.symbols("b")
z = sp.symbols("c")

p = sp.symbols('p')  # density

m = p * x * y * z  # mass

# Calculate Inertia Tensor about Coordinate Axis in Center of Rectangular Solid (based on Values and Lengths)

IT_matrix = sp.zeros(3,3)
#sp.pprint(IT_matrix)

Ixx = m/12 * (y**2 + z**2)
Ixy = -m*x*y* 0
Ixz = -m*x*z * 0
Iyx = -m*x*y * 0
Iyy = m/12 * (x**2 + z**2)
Iyz = -m*y*z * 0
Izx = -m*x*z * 0
Izy = -m*y*z * 0
Izz = m/12 * (x**2 + y**2)

IT_matrix[0,0] = Ixx
IT_matrix[0,1] = Ixy
IT_matrix[0,2] = Ixz
IT_matrix[1,0] = Iyx
IT_matrix[1,1] = Iyy
IT_matrix[1,2] = Iyz
IT_matrix[2,0] = Izx
IT_matrix[2,1] = Izy
IT_matrix[2,2] = Izz

#sp.pprint(IT_matrix)

# Calculate Inertia Tensor about Coordinate Axis about Corner of Rectangular Solid (based on Values and Lengths)
IT_matrix_corner = sp.zeros(3,3)

Ixy_corner = 0
Ixz_corner = 0
Iyx_corner = 0
Iyz_corner = 0
Izx_corner = 0
Izy_corner = 0

dx = x/2
dy = y/2
dz = z/2

IT_matrix_corner[0,0] = Ixx + m*dx**2
IT_matrix_corner[0,1] = Ixy_corner
IT_matrix_corner[0,2] = Ixz_corner
IT_matrix_corner[1,0] = Iyx_corner
IT_matrix_corner[1,1] = Iyy + m*dy**2
IT_matrix_corner[1,2] = Iyz_corner
IT_matrix_corner[2,0] = Izx_corner
IT_matrix_corner[2,1] = Izy_corner
IT_matrix_corner[2,2] = Izz + m*dz**2
sp.pprint(IT_matrix_corner)

