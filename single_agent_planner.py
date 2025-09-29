import heapq

def move(loc, dir):
    directions = [(0, -1), (1, 0), (0, 1), (-1, 0)]
    return loc[0] + directions[dir][0], loc[1] + directions[dir][1]


def get_sum_of_cost(paths):
    rst = 0
    for path in paths:
        rst += len(path) - 1
    return rst


def compute_heuristics(my_map, goal):
    # Use Dijkstra to build a shortest-path tree rooted at the goal location
    open_list = []
    closed_list = dict()
    root = {'loc': goal, 'cost': 0}
    heapq.heappush(open_list, (root['cost'], goal, root))
    closed_list[goal] = root
    while len(open_list) > 0:
        (cost, loc, curr) = heapq.heappop(open_list)
        for dir in range(4):
            child_loc = move(loc, dir)
            child_cost = cost + 1
            if child_loc[0] < 0 or child_loc[0] >= len(my_map) \
               or child_loc[1] < 0 or child_loc[1] >= len(my_map[0]):
               continue
            if my_map[child_loc[0]][child_loc[1]]:
                continue
            child = {'loc': child_loc, 'cost': child_cost}
            if child_loc in closed_list:
                existing_node = closed_list[child_loc]
                if existing_node['cost'] > child_cost:
                    closed_list[child_loc] = child
                    # open_list.delete((existing_node['cost'], existing_node['loc'], existing_node))
                    heapq.heappush(open_list, (child_cost, child_loc, child))
            else:
                closed_list[child_loc] = child
                heapq.heappush(open_list, (child_cost, child_loc, child))

    # build the heuristics table
    h_values = dict()
    for loc, node in closed_list.items():
        h_values[loc] = node['cost']
    return h_values


def build_constraint_table(constraints, agent):
    ##############################
    # Task 1.2/1.3: Return a table that constains the list of constraints of
    #               the given agent for each time step. The table can be used
    #               for a more efficient constraint violation check in the 
    #               is_constrained function.

    constraint_table = {}
    
    for constraint in constraints:
        # Only consider constraints for this specific agent
        if constraint['agent'] == agent:
            timestep = constraint['timestep']
            
            # Initialize the list for this timestep if it doesn't exist
            if timestep not in constraint_table:
                constraint_table[timestep] = []
            
            # Add this constraint to the list for this timestep
            constraint_table[timestep].append(constraint)
    
    return constraint_table


def get_location(path, time):
    if time < 0:
        return path[0]
    elif time < len(path):
        return path[time]
    else:
        return path[-1]  # wait at the goal location


def get_path(goal_node):
    path = []
    curr = goal_node
    while curr is not None:
        path.append(curr['loc'])
        curr = curr['parent']
    path.reverse()
    return path


def is_constrained(curr_loc, next_loc, next_time, constraint_table):
    ##############################
    # Task 1.2/1.3: Check if a move from curr_loc to next_loc at time step next_time violates
    #               any given constraint. For efficiency the constraints are indexed in a constraint_table
    #               by time step, see build_constraint_table.

    # Check if there are any constraints for this timestep
    if next_time not in constraint_table:
        return False
    
    # Check each constraint for this timestep
    for constraint in constraint_table[next_time]:
        # For vertex constraints, check if next_loc is in the constraint's location list
        if 'loc' in constraint:
            constraint_locs = constraint['loc']
            
            # Vertex constraint: single location (length 1)
            if len(constraint_locs) == 1:
                if next_loc == constraint_locs[0]:
                    return True
            
            # Edge constraint: two locations (length 2) - from loc[0] to loc[1]
            elif len(constraint_locs) == 2:
                if curr_loc == constraint_locs[0] and next_loc == constraint_locs[1]:
                    return True
    
    return False


def push_node(open_list, node):
    heapq.heappush(open_list, (node['g_val'] + node['h_val'], node['h_val'], node['loc'], node))


def pop_node(open_list):
    _, _, _, curr = heapq.heappop(open_list)
    return curr


def compare_nodes(n1, n2):
    """Return true is n1 is better than n2."""
    return n1['g_val'] + n1['h_val'] < n2['g_val'] + n2['h_val']


def a_star(my_map, start_loc, goal_loc, h_values, agent, constraints, horizon=None):
    """ my_map      - binary obstacle map
        start_loc   - start position
        goal_loc    - goal position
        agent       - the agent that is being re-planned
        constraints - constraints defining where robot should or cannot go at each timestep
        horizon     - maximum time horizon (optional)
    """

    ##############################
    # Task 1.1: Extend the A* search to search in the space-time domain
    #           rather than space domain, only.

    open_list = []
    closed_list = dict()
    earliest_goal_timestep = 0
    h_value = h_values[start_loc]
    
    # Build constraint table for efficient constraint checking
    constraint_table = build_constraint_table(constraints, agent)
    
    # Add time step to root node (starting at time 0)
    root = {'loc': start_loc, 'g_val': 0, 'h_val': h_value, 'parent': None, 'timestep': 0}
    push_node(open_list, root)
    # Use (location, time) tuple as key for closed_list
    closed_list[(root['loc'], root['timestep'])] = root
    while len(open_list) > 0:
        curr = pop_node(open_list)
        
        # Task 2.4: Prune nodes that exceed horizon
        if horizon is not None and curr['timestep'] > horizon:
            continue
            
        #############################
        # Task 1.4: Adjust the goal test condition to handle goal constraints
        if curr['loc'] == goal_loc:
            # Check if the agent can stay at the goal without violating constraints
            # We need to ensure the agent can remain at the goal indefinitely
            goal_safe = True
            
            # Check if there are any future constraints that would prevent staying at goal
            # We'll check until horizon (if specified) or a reasonable number of timesteps
            max_check_time = horizon if horizon is not None else curr['timestep'] + 50
            
            for future_time in range(curr['timestep'], max_check_time):
                if is_constrained(goal_loc, goal_loc, future_time, constraint_table):
                    goal_safe = False
                    break
            
            if goal_safe:
                return get_path(curr)
            # If not safe, continue searching for a path that avoids future constraints
        
        # Generate child nodes for moving in 4 directions
        for dir in range(4):
            child_loc = move(curr['loc'], dir)
            # Check bounds
            if child_loc[0] < 0 or child_loc[0] >= len(my_map) or \
               child_loc[1] < 0 or child_loc[1] >= len(my_map[0]):
                continue
            # Check obstacles
            if my_map[child_loc[0]][child_loc[1]]:
                continue
            
            child_timestep = curr['timestep'] + 1
            
            # Check constraints - skip this child if it violates constraints
            if is_constrained(curr['loc'], child_loc, child_timestep, constraint_table):
                continue
            
            child = {'loc': child_loc,
                    'g_val': curr['g_val'] + 1,
                    'h_val': h_values[child_loc],
                    'parent': curr,
                    'timestep': child_timestep}
            
            # Use (location, time) tuple as key
            child_key = (child['loc'], child['timestep'])
            if child_key in closed_list:
                existing_node = closed_list[child_key]
                if compare_nodes(child, existing_node):
                    closed_list[child_key] = child
                    push_node(open_list, child)
            else:
                closed_list[child_key] = child
                push_node(open_list, child)
        
        # Task 1.1 Step 3: Add a child node where the agent waits in its current cell
        wait_timestep = curr['timestep'] + 1
        
        # Check constraints for waiting action
        if not is_constrained(curr['loc'], curr['loc'], wait_timestep, constraint_table):
            wait_child = {'loc': curr['loc'],
                         'g_val': curr['g_val'] + 1,
                         'h_val': curr['h_val'],  # Same location, same heuristic
                         'parent': curr,
                         'timestep': wait_timestep}
            
            wait_key = (wait_child['loc'], wait_child['timestep'])
            if wait_key in closed_list:
                existing_node = closed_list[wait_key]
                if compare_nodes(wait_child, existing_node):
                    closed_list[wait_key] = wait_child
                    push_node(open_list, wait_child)
            else:
                closed_list[wait_key] = wait_child
                push_node(open_list, wait_child)

    return None  # Failed to find solutions
