import matplotlib.pyplot as plt
import numpy as np
from scipy.interpolate import CubicSpline

class Car:
    #Initilaiyation
    def __init__(self, pos=(0.0, 0.0), vel=(0.1, 0.0), mass=1.0): 
        self.pos = np.array(pos, dtype=float)
        self.vel = np.array(vel, dtype=float)
        self.acc = np.array([0.0, 0.0], dtype=float)
        
        self.mu = 1.0  
        self.mass = mass
        self.g  = 9.81
        self.is_slipping = False

    #update in every tick
    def update(self, dt, a_lon, a_lat, iswall=False):
        if iswall:
            self.vel = np.array([0.0, 0.0]) # Sebesség lenullázása
            self.acc = np.array([0.0, 0.0])
            return
        
        # magnitude of the current velocity
        vel_mag = np.linalg.norm(self.vel)
        # velocity vector normaled
        dir_lon = self.vel / vel_mag 
        # perpendicular vector to the left 
        dir_lat = np.array([-dir_lon[1], dir_lon[0]]) 

        # maximal velocity magnitude sideways
        max_a = self.mu * self.g
        # requested velocity magnitude
        req_total = np.hypot(a_lon, a_lat) 

        
        if req_total > max_a:
            #if slipping
            # normalizing to the max
            scale = max_a / req_total
            a_lon *= scale
            a_lat *= scale
            self.is_slipping = True
        else:
            self.is_slipping = False
            
        self.acc = (a_lon * dir_lon) + (a_lat * dir_lat) 
        
        self.vel += self.acc * dt
        self.pos += self.vel * dt

    #changed to use center and width (E)
    def wallcheck(self, center, width):
        dist = np.min(np.linalg.norm(center-self.pos, axis=1))
        if dist > (width / 2.0):
            return True
        else:
            return False
        


# --- TEST ---
# Above this, I only changed wallcheck
# This is where I'm starting to add, prev is untouched (Erik):
# Doing a custom track using splines, 12 points, 3rd order poly, closed loop, 100 points between each
# (13 actually, first and last has to be the same:)
points = np.array([(0, 0), (60, 0), (110, 10), (120, 50), (90, 70), (60, 55),
                   (35, 75), (50, 110), (10, 125), (-35, 100), (-45, 40), (-30, 8), (0, 0)])
width = 15.0
# the distance between points:
s = np.linalg.norm(np.diff(points, axis=0), axis=1)
total_s = np.concatenate(([0.0], np.cumsum(s)))

# both x and y included in the spline, bc_type='periodic' to make it a closed loop
spline = CubicSpline(total_s, points, bc_type='periodic')
# getting the 1200 points along the spline, 100 between each of the 12 segments
s_fine = np.linspace(0, total_s[-1], 1200)
center = spline(s_fine)

# the direction is the tangent (first derivative) of the spline, normalized
tangent = spline(s_fine, 1)
tangent /= np.linalg.norm(tangent, axis=1, keepdims=True) #make sure dims work

#getting the normal vector to the left of the tangent
normal = np.empty_like(tangent)
normal[:, 0] = -tangent[:, 1]
normal[:, 1] = tangent[:, 0]

# getting the sides
left_wall = center + (normal * (width / 2.0))
right_wall = center - (normal * (width / 2.0))

#starting pos and v:
start_pos = center[0]
start_vel = tangent[0] * 15.0 

#just changing the given values:
my_car = Car(pos=start_pos, vel=start_vel)
ideal_car = Car(pos=start_pos, vel=start_vel)
ideal_car.mu = 100000.0 
#only changes below this are to the R-s and positions in the update and plotting

history_x, history_y = [], []
id_history_x, id_history_y = [], []
 
dt = 0.01
t = 0.0

while t < 10.0:
    gas = 1.0 
    steer = 4.5

    

    my_car.update(dt, a_lon=gas, a_lat=steer, iswall=my_car.wallcheck(center, width))
    ideal_car.update(dt, a_lon=gas, a_lat=steer,iswall=ideal_car.wallcheck(center, width) )
    
    history_x.append(my_car.pos[0])
    history_y.append(my_car.pos[1])
    id_history_x.append(ideal_car.pos[0])
    id_history_y.append(ideal_car.pos[1])
    
    t += dt

plt.plot(id_history_x, id_history_y, label="Ideal Car (No slipping)", color="blue", linestyle="--")
plt.plot(history_x, history_y, label="Real Car (Sliding outwards)", color="yellow")
plt.plot(right_wall[:, 0], right_wall[:, 1], color="black", linewidth=2, label="Outer")
plt.plot(left_wall[:, 0], left_wall[:, 1], color="black", linewidth=2, label="Inner Wall")
plt.plot(center[:, 0], center[:, 1], color="gray", linestyle="--", label="Middle line")
plt.xlabel("X Position (m)")
plt.ylabel("Y Position (m)")
plt.title("Real and Ideal car")
plt.legend()
plt.axis('equal')
plt.grid(True)
plt.show()

