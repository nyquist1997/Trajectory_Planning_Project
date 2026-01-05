import numpy as np
import heapq

class Node:
    def __init__(self, position, parent=None):
        self.position = position
        self.parent = parent
        self.g = 0
        self.h = 0
        self.f = 0

    def __lt__(self, other):
        return self.f < other.f

class AStarPlanner:
    def __init__(self, env, start, goal, step_size=0.5, heuristic_weight=2.0):
        self.env = env
        self.start = np.array(start)
        self.goal = np.array(goal)
        self.step_size = step_size
        self.heuristic_weight = heuristic_weight
        self.motions = self._get_motions()

    def _get_motions(self):
        # 26-connectivity in 3D
        motions = []
        for dx in [-1, 0, 1]:
            for dy in [-1, 0, 1]:
                for dz in [-1, 0, 1]:
                    if dx == 0 and dy == 0 and dz == 0:
                        continue
                    motions.append(np.array([dx, dy, dz]))
        return motions

    def heuristic(self, node_pos, goal_pos):
        return np.linalg.norm(node_pos - goal_pos)

    def plan(self):
        start_tuple = tuple(np.round(self.start, 2))
        start_node = Node(start_tuple)
        start_node.g = 0
        start_node.h = self.heuristic(self.start, self.goal)
        start_node.f = start_node.g + self.heuristic_weight * start_node.h

        open_list = []
        heapq.heappush(open_list, start_node)
        
        g_costs = {start_tuple: 0}
        
        goal_node = None
        path_found = False
        
        max_iter = 100000
        iter_count = 0

        print("Start planning...")
        while open_list and iter_count < max_iter:
            iter_count += 1
            if iter_count % 5000 == 0:
                print(f"Iteration: {iter_count}, Open List Size: {len(open_list)}")

            current_node = heapq.heappop(open_list)
            
            curr_pos_arr = np.array(current_node.position)

            if np.linalg.norm(curr_pos_arr - self.goal) < self.step_size:
                goal_node = Node(tuple(self.goal), current_node)
                path_found = True
                print(f"Goal found in {iter_count} iterations!")
                break
            
            if current_node.g > g_costs.get(current_node.position, float('inf')):
                continue

            for motion in self.motions:
                new_pos_arr = curr_pos_arr + motion * self.step_size
                new_pos_tuple = tuple(np.round(new_pos_arr, 2))
                
                if self.env.is_outside(new_pos_arr) or self.env.is_collide(new_pos_arr):
                    continue
                
                new_g = current_node.g + np.linalg.norm(motion * self.step_size)
                
                if new_g < g_costs.get(new_pos_tuple, float('inf')):
                    g_costs[new_pos_tuple] = new_g
                    new_node = Node(new_pos_tuple, current_node)
                    new_node.g = new_g
                    new_node.h = self.heuristic(new_pos_arr, self.goal)
                    new_node.f = new_node.g + self.heuristic_weight * new_node.h
                    heapq.heappush(open_list, new_node)

        if path_found:
            path = []
            node = goal_node
            while node:
                path.append(node.position)
                node = node.parent
            return np.array(path[::-1])
        else:
            print("No path found.")
            return np.array([])
            











