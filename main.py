import matplotlib.pyplot as plt
import numpy as np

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
    
    def wallcheck(self,R_inner, R_outer):
        dist = np.linalg.norm(self.pos)
        if dist < R_inner or dist > R_outer:
            return True
        else:
            return False
        


# --- TEST ---

# test Curve
R_center = 50.0  
width = 15.0     
R_inner = R_center - (width / 2)
R_outer = R_center + (width / 2)


theta = np.linspace(0, np.pi, 100)
center_x = R_center * np.cos(theta)
center_y = R_center * np.sin(theta)
inner_x = R_inner * np.cos(theta)
inner_y = R_inner * np.sin(theta)
outer_x = R_outer * np.cos(theta)
outer_y = R_outer * np.sin(theta)


my_car = Car(pos=(R_center, 0.0), vel=(0.0, 15.0))
ideal_car = Car(pos=(R_center, 0.0), vel=(0.0, 15.0))
ideal_car.mu = 100000.0 

history_x, history_y = [], []
id_history_x, id_history_y = [], []
 
dt = 0.01
t = 0.0

while t < 10.0:
    gas = 1.0 
    steer = 4.5

    

    my_car.update(dt, a_lon=gas, a_lat=steer, iswall=my_car.wallcheck(R_inner, R_outer))
    ideal_car.update(dt, a_lon=gas, a_lat=steer,iswall=ideal_car.wallcheck(R_inner, R_outer) )
    
    history_x.append(my_car.pos[0])
    history_y.append(my_car.pos[1])
    id_history_x.append(ideal_car.pos[0])
    id_history_y.append(ideal_car.pos[1])
    
    t += dt

plt.plot(id_history_x, id_history_y, label="Ideal Car (No slipping)", color="blue", linestyle="--")
plt.plot(history_x, history_y, label="Real Car (Sliding outwards)", color="yellow")
plt.plot(outer_x, outer_y, color="black", linewidth=2, label="Outer")
plt.plot(inner_x, inner_y, color="black", linewidth=2, label="Inner Wall")
plt.plot(center_x, center_y, color="gray", linestyle="--", label="Middle line")
plt.xlabel("X Position (m)")
plt.ylabel("Y Position (m)")
plt.title("Real and Ideal car")
plt.legend()
plt.axis('equal')
plt.grid(True)
plt.show()

