import time as timer
import heapq
import random
from single_agent_planner import compute_heuristics, a_star, get_location, get_sum_of_cost


def detect_collision(path1, path2):
    ##############################
    # Task 3.1: Return the first collision that occurs between two robot paths (or None if there is no collision)
    #           There are two types of collisions: vertex collision and edge collision.
    #           A vertex collision occurs if both robots occupy the same location at the same timestep
    #           An edge collision occurs if the robots swap their location at the same timestep.
    #           You should use "get_location(path, t)" to get the location of a robot at time t.

    # Determine the maximum time to check (longest path + some buffer for goal waiting)
    max_time = max(len(path1), len(path2))
    
    for t in range(max_time):
        # Get locations at time t
        loc1_t = get_location(path1, t)
        loc2_t = get_location(path2, t)
        
        # Check for vertex collision
        if loc1_t == loc2_t:
            return {
                'loc': [loc1_t],  # Single location for vertex collision
                'timestep': t
            }
        
        # Check for edge collision (swapping) - only if t > 0
        if t > 0:
            loc1_prev = get_location(path1, t - 1)
            loc2_prev = get_location(path2, t - 1)
            
            # Edge collision: agents swap positions
            if loc1_prev == loc2_t and loc2_prev == loc1_t and loc1_prev != loc1_t:
                return {
                    'loc': [loc1_prev, loc1_t],  # Two locations for edge collision
                    'timestep': t
                }
    
    return None  # No collision found


def detect_collisions(paths):
    ##############################
    # Task 3.1: Return a list of first collisions between all robot pairs.
    #           A collision can be represented as dictionary that contains the id of the two robots, the vertex or edge
    #           causing the collision, and the timestep at which the collision occurred.
    #           You should use your detect_collision function to find a collision between two robots.

    collisions = []
    
    # Check all pairs of agents
    for i in range(len(paths)):
        for j in range(i + 1, len(paths)):
            collision = detect_collision(paths[i], paths[j])
            if collision is not None:
                # Add agent IDs to the collision
                collision['a1'] = i
                collision['a2'] = j
                collisions.append(collision)
    
    return collisions


def standard_splitting(collision):
    ##############################
    # Task 3.2: Return a list of (two) constraints to resolve the given collision
    #           Vertex collision: the first constraint prevents the first agent to be at the specified location at the
    #                            specified timestep, and the second constraint prevents the second agent to be at the
    #                            specified location at the specified timestep.
    #           Edge collision: the first constraint prevents the first agent to traverse the specified edge at the
    #                          specified timestep, and the second constraint prevents the second agent to traverse the
    #                          specified edge at the specified timestep

    constraints = []
    
    # Extract collision information
    agent1 = collision['a1']
    agent2 = collision['a2']
    location = collision['loc']
    timestep = collision['timestep']
    
    if len(location) == 1:
        # Vertex collision: both agents at same location
        pos = location[0]
        
        # Constraint 1: prevent agent1 from being at pos at timestep
        constraint1 = {
            'agent': agent1,
            'loc': [pos],
            'timestep': timestep
        }
        
        # Constraint 2: prevent agent2 from being at pos at timestep
        constraint2 = {
            'agent': agent2,
            'loc': [pos],
            'timestep': timestep
        }
        
        constraints.append(constraint1)
        constraints.append(constraint2)
        
    elif len(location) == 2:
        # Edge collision: agents swap positions
        pos1, pos2 = location[0], location[1]
        
        # Constraint 1: prevent agent1 from traversing edge pos1->pos2 at timestep
        constraint1 = {
            'agent': agent1,
            'loc': [pos1, pos2],
            'timestep': timestep
        }
        
        # Constraint 2: prevent agent2 from traversing edge pos2->pos1 at timestep (reverse direction)
        constraint2 = {
            'agent': agent2,
            'loc': [pos2, pos1],  # Reverse the edge direction
            'timestep': timestep
        }
        
        constraints.append(constraint1)
        constraints.append(constraint2)
    
    return constraints


def disjoint_splitting(collision):
    ##############################
    # Task 4.1: Return a list of (two) constraints to resolve the given collision
    #           Vertex collision: the first constraint enforces one agent to be at the specified location at the
    #                            specified timestep, and the second constraint prevents the same agent to be at the
    #                            same location at the timestep.
    #           Edge collision: the first constraint enforces one agent to traverse the specified edge at the
    #                          specified timestep, and the second constraint prevents the same agent to traverse the
    #                          specified edge at the specified timestep
    #           Choose the agent randomly

    pass


class CBSSolver(object):
    """The high-level search of CBS."""

    def __init__(self, my_map, starts, goals):
        """my_map   - list of lists specifying obstacle positions
        starts      - [(x1, y1), (x2, y2), ...] list of start locations
        goals       - [(x1, y1), (x2, y2), ...] list of goal locations
        """

        self.my_map = my_map
        self.starts = starts
        self.goals = goals
        self.num_of_agents = len(goals)

        self.num_of_generated = 0
        self.num_of_expanded = 0
        self.CPU_time = 0

        self.open_list = []

        # compute heuristics for the low-level search
        self.heuristics = []
        for goal in self.goals:
            self.heuristics.append(compute_heuristics(my_map, goal))

    def push_node(self, node):
        heapq.heappush(self.open_list, (node['cost'], len(node['collisions']), self.num_of_generated, node))
        print("Generate node {}".format(self.num_of_generated))
        self.num_of_generated += 1

    def pop_node(self):
        _, _, id, node = heapq.heappop(self.open_list)
        print("Expand node {}".format(id))
        self.num_of_expanded += 1
        return node

    def find_solution(self, disjoint=True):
        """ Finds paths for all agents from their start locations to their goal locations

        disjoint    - use disjoint splitting or not
        """

        self.start_time = timer.time()

        # Generate the root node
        # constraints   - list of constraints
        # paths         - list of paths, one for each agent
        #               [[(x11, y11), (x12, y12), ...], [(x21, y21), (x22, y22), ...], ...]
        # collisions     - list of collisions in paths
        root = {'cost': 0,
                'constraints': [],
                'paths': [],
                'collisions': []}
        for i in range(self.num_of_agents):  # Find initial path for each agent
            path = a_star(self.my_map, self.starts[i], self.goals[i], self.heuristics[i],
                          i, root['constraints'])
            if path is None:
                raise BaseException('No solutions')
            root['paths'].append(path)

        root['cost'] = get_sum_of_cost(root['paths'])
        root['collisions'] = detect_collisions(root['paths'])
        self.push_node(root)

        ##############################
        # Task 3.3: High-Level Search
        # Implement the CBS algorithm following Algorithm 1
        
        while len(self.open_list) > 0:
            # Step 1: Get the next node from the open list (lowest cost)
            P = self.pop_node()
            
            # Step 2: If this node has no collision, return solution
            if len(P['collisions']) == 0:
                self.print_results(P)
                return P['paths']
            
            # Step 3: Choose the first collision and convert to constraints
            collision = P['collisions'][0]  # Choose first collision
            constraints = standard_splitting(collision)
            
            # Step 4: Create child nodes for each constraint
            for constraint in constraints:
                # Create new child node Q
                Q = {'cost': 0,
                     'constraints': P['constraints'] + [constraint],  # Add new constraint
                     'paths': P['paths'][:],  # Copy paths (will be modified)
                     'collisions': []}
                
                # Get the agent affected by this constraint
                agent = constraint['agent']
                
                # Replan path for the affected agent with new constraints
                path = a_star(self.my_map, self.starts[agent], self.goals[agent], 
                             self.heuristics[agent], agent, Q['constraints'])
                
                if path is not None:
                    # Replace the path of the affected agent
                    Q['paths'][agent] = path
                    
                    # Update cost and detect new collisions
                    Q['cost'] = get_sum_of_cost(Q['paths'])
                    Q['collisions'] = detect_collisions(Q['paths'])
                    
                    # Add child node to OPEN
                    self.push_node(Q)
        
        # If we reach here, no solution was found
        raise BaseException('No solutions')


    def print_results(self, node):
        print("\n Found a solution! \n")
        CPU_time = timer.time() - self.start_time
        print("CPU time (s):    {:.2f}".format(CPU_time))
        print("Sum of costs:    {}".format(get_sum_of_cost(node['paths'])))
        print("Expanded nodes:  {}".format(self.num_of_expanded))
        print("Generated nodes: {}".format(self.num_of_generated))
