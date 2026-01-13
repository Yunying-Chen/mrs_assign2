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
    def __init__(self):
        # self.cf_dict = cf_dict
        self.neighbor_distance = 0.5  # meters
        self.max_velocity = 0.05 # meters per second

    def navigate_to_waypoint(self, current_cf, goal):
        if goal is None:
            return np.zeros(3)
        if current_cf.id!=1:
            return np.zeros(3)

        goal_point = np.array(goal)
        direction = goal_point - current_cf.position
        dist = np.linalg.norm(direction)

        # Stop near the goal
        goal_tol = 0.1
        if dist < goal_tol:
            return np.zeros(3)

        # k_goal = 0.8
        return direction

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
            direction = current_cf.position - neighbor.position
            distance = np.linalg.norm(direction)
            if 0 < distance < self.neighbor_distance:
                sep_vec += direction / (distance**2)
        return sep_vec

    def consensus_control(self,current_cf):
        current_id = current_cf.id
        consensus_vel = np.zeros(3)
        for idx in range(1, len(self.cf_dict)+1):
            if idx == current_id:
                continue
            aij = self.adjacency_matrix[current_id-1][idx-1]

                
            if self.formation:
                consensus_vel += aij * ((self.cf_dict[idx].position - current_cf.position)- (np.array(self.formation[idx-1]) - np.array(self.formation[current_id-1])))
                # if current_id==1:
                #     print(f'current idx:{idx}:{self.cf_dict[idx].position - current_cf.position} , {(np.array(self.formation[idx-1]) - np.array(self.formation[current_id-1]))}')
                    
            else:
                consensus_vel += aij * ((self.cf_dict[idx].position - current_cf.position))

        return consensus_vel

    def update_crazyflies(self,cf_dict,adjacency_matrix=None,formation=None,goal=None):
        self.cf_dict = cf_dict
        self.adjacency_matrix = adjacency_matrix
        self.formation = formation

        
        for cf in self.cf_dict.values():
            neighbors = self.compute_neighbors(cf.id)
            separation = self.compute_seperation(cf, neighbors)
            consensus_velocity = self.consensus_control(cf)
            navigate_to_goal = self.navigate_to_waypoint(cf,goal)
            new_vel =  consensus_velocity + navigate_to_goal + separation

            # vel_x = new_vel[0]
            # vel_y = new_vel[1]
            # vel_x = min(vel_x,self.max_velocity)
            # vel_x = max(vel_x,-self.max_velocity)
            # vel_y = min(vel_y,self.max_velocity)
            # vel_y = max(vel_y,-self.max_velocity)
            # new_vel[0]=vel_x
            # new_vel[1]=vel_y

            norm_vel = np.linalg.norm(new_vel)
            if norm_vel > self.max_velocity:
                new_vel = (new_vel / norm_vel) * self.max_velocity
           
            self.cf_dict[cf.id].set_velocity(new_vel)

        return self.cf_dict