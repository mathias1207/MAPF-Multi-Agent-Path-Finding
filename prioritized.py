import time as timer
from single_agent_planner import compute_heuristics, a_star, get_sum_of_cost


class PrioritizedPlanningSolver(object):
    """A planner that plans for each robot sequentially."""

    def __init__(self, my_map, starts, goals):
        """my_map   - list of lists specifying obstacle positions
        starts      - [(x1, y1), (x2, y2), ...] list of start locations
        goals       - [(x1, y1), (x2, y2), ...] list of goal locations
        """

        self.my_map = my_map
        self.starts = starts
        self.goals = goals
        self.num_of_agents = len(goals)

        self.CPU_time = 0

        # compute heuristics for the low-level search
        self.heuristics = []
        for goal in self.goals:
            self.heuristics.append(compute_heuristics(my_map, goal))

    def find_solution(self):
        """ Finds paths for all agents from their start locations to their goal locations."""

        start_time = timer.time()
        result = []
        constraints = []
        
        # Task 2.4: Calculate unified horizon H for all agents
        # H = max over all agents of (shortest_distance + 2*|V|)
        env_size = len(self.my_map) * len(self.my_map[0])  # |V|
        
        # Calculate H based on shortest distances + buffer
        max_horizon = 0
        for i in range(self.num_of_agents):
            # Estimate shortest distance (Manhattan distance)
            start = self.starts[i]
            goal = self.goals[i]
            shortest_dist = abs(start[0] - goal[0]) + abs(start[1] - goal[1])
            # Be more generous for priority conflicts: use 4*|V| instead of 2*|V|
            agent_horizon = shortest_dist + 4 * env_size
            max_horizon = max(max_horizon, agent_horizon)
        
        # Unified horizon H for all agents - be more generous
        H = max_horizon  # Remove cap temporarily to see what's needed
        print(f"Using unified horizon H = {H}")

        # Task 2.1: Implementing Prioritized Planning
        # Remove manual constraints from Task 1.5 - we'll add them automatically now

        for i in range(self.num_of_agents):  # Find path for each agent
            path = a_star(self.my_map, self.starts[i], self.goals[i], self.heuristics[i],
                          i, constraints, H)  # Pass horizon H
            if path is None:
                raise BaseException('No solutions')
            result.append(path)

            ##############################
            # Task 2.1: Add vertex constraints here
            # For each position in the current agent's path, add constraints for all future agents
            
            for t, pos in enumerate(path):
                # Add vertex constraint for all future agents (i+1, i+2, ..., num_agents-1)
                for future_agent in range(i + 1, self.num_of_agents):
                    vertex_constraint = {
                        'agent': future_agent,
                        'loc': [pos],  # Single location for vertex constraint
                        'timestep': t
                    }
                    constraints.append(vertex_constraint)
            
            # Task 2.2: Add edge constraints here
            # For each consecutive pair of positions in the path, add edge constraints
            for t in range(len(path) - 1):
                pos_from = path[t]
                pos_to = path[t + 1]
                
                # Add edge constraint for all future agents
                for future_agent in range(i + 1, self.num_of_agents):
                    edge_constraint = {
                        'agent': future_agent,
                        'loc': [pos_from, pos_to],  # Two locations for edge constraint
                        'timestep': t + 1  # The timestep when the move happens
                    }
                    constraints.append(edge_constraint)
                    
                    # Add reverse edge constraint (swapping constraint)
                    # Prevent future agent from moving from pos_to to pos_from at the same time
                    reverse_edge_constraint = {
                        'agent': future_agent,
                        'loc': [pos_to, pos_from],  # Reverse direction
                        'timestep': t + 1  # Same timestep
                    }
                    constraints.append(reverse_edge_constraint)
            
            # Task 2.3/2.4: Add goal constraints until horizon H
            # Once an agent reaches its goal, it stays there until H
            
            goal_pos = path[-1]  # Last position in path (the goal)
            goal_time = len(path) - 1  # Time when agent reaches goal
            
            # Reserve goal position from goal_time to H
            for future_time in range(goal_time, H):
                for future_agent in range(i + 1, self.num_of_agents):
                    # Vertex constraint: future agent cannot be at goal position
                    goal_constraint = {
                        'agent': future_agent,
                        'loc': [goal_pos],
                        'timestep': future_time
                    }
                    constraints.append(goal_constraint)

            ##############################

        # Task 2.4: Validate final solution for collisions
        if self.validate_solution(result, H):
            self.CPU_time = timer.time() - start_time
            print("\n Found a solution! \n")
            print("CPU time (s):    {:.2f}".format(self.CPU_time))
            print("Sum of costs:    {}".format(get_sum_of_cost(result)))
            print(result)
            return result
        else:
            raise BaseException(f'No collision-free solution found within horizon {H}')
    
    def validate_solution(self, paths, horizon):
        """Validate that the solution has no collisions within the given horizon."""
        # Check for vertex collisions
        for t in range(horizon):
            positions_at_t = {}
            for agent_id, path in enumerate(paths):
                if t < len(path):
                    pos = path[t]
                else:
                    # Agent stays at goal after reaching it
                    pos = path[-1]
                
                if pos in positions_at_t:
                    print(f"VERTEX COLLISION: Agents {positions_at_t[pos]} and {agent_id} both at {pos} at time {t}")
                    return False
                positions_at_t[pos] = agent_id
        
        # Check for edge collisions (swapping)
        for t in range(1, horizon):
            for agent1 in range(len(paths)):
                for agent2 in range(agent1 + 1, len(paths)):
                    # Get positions at t-1 and t for both agents
                    pos1_prev = paths[agent1][t-1] if t-1 < len(paths[agent1]) else paths[agent1][-1]
                    pos1_curr = paths[agent1][t] if t < len(paths[agent1]) else paths[agent1][-1]
                    pos2_prev = paths[agent2][t-1] if t-1 < len(paths[agent2]) else paths[agent2][-1]
                    pos2_curr = paths[agent2][t] if t < len(paths[agent2]) else paths[agent2][-1]
                    
                    # Check for edge collision (swapping)
                    if pos1_prev == pos2_curr and pos1_curr == pos2_prev and pos1_prev != pos1_curr:
                        print(f"EDGE COLLISION: Agents {agent1} and {agent2} swap positions {pos1_prev}<->{pos2_prev} at time {t}")
                        return False
        
        return True
