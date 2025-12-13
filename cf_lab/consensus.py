import numpy as np
import math
from scipy.spatial import cKDTree

class Crazyflie:
    def __init__(self,id,position=np.zeros(3)):
        self.id = id
        # self.velocity = velocity #(vx,vy,vz)
        self.position = position #(x,y,z)
        # self.heading = np.arctan2(velocity[1], velocity[0]) if np.linalg.norm(velocity) > 0 else 0.0
    
    def set_velocity(self,new_velocity):
        self.velocity = new_velocity
  
    def set_position(self,new_position):
        self.position = new_position
    
    def get_position(self):
        return self.position


class Consensus_class:
    def __init__(self,cf_dict):
        self.cf_dict = cf_dict
        self.neighbor_distance = 0.5  # meters
        self.max_velocity = 0.5 # meters per second


    def compute_neighbors(self, current_cf_id):
        positions = np.array([cf.position for cf in self.cf_dict.values()])
        cf_ids = list(self.cf_dict.keys())
        tree = cKDTree(positions)

        current_cf = self.cf_dict[current_cf_id]
        indices = tree.query_ball_point(current_cf.position, self.neighbor_distance)

        neighbors = []
        for idx in indices:
            neighbor_id = cf_ids[idx]
            if neighbor_id == current_cf_id:
                continue
            neighbor = self.cf_dict[neighbor_id]

            direction = neighbor.position - current_cf.position
            distance = np.linalg.norm(direction)
            if 0 < distance <= self.neighbor_distance:
                neighbors.append(neighbor)
        return neighbors

    def compute_seperation(self,current_cf,neighbors):
        sep_vec = np.zeros(3)
        for neighbor in neighbors:
            direction = neighbor.position - current_cf.position
            distance = np.linalg.norm(direction)
            if 0 < distance < self.neighbor_distance:
                sep_vec += direction / (distance **2)
        norm = np.linalg.norm(sep_vec)
        # normalize seperation to unit vector
        return -sep_vec 

    def consensus_control(self,current_cf):
        
        # Todo

        return consensus_vel

    def update_crazyflies(self,adjacency_matrix=None,formation=None):

        self.adjacency_matrix = adjacency_matrix
        self.formation = formation
        
        for cf in self.cf_dict.values():
            neighbors = self.compute_neighbors(cf.id)
            separation = self.compute_seperation(cf, neighbors)
            consensus_velocity = self.consensus_control(cf)

            new_vel = 

            norm_vel = np.linalg.norm(new_vel)
            if norm_vel > self.max_velocity:
                new_vel = (new_vel / norm_vel) * self.max_velocity
           
            self.cf_dict[cf.id].set_velocity(new_vel)

        return self.cf_dict