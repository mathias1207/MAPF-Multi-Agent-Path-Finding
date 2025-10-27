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
    # Task 1.2/1.3 + Improvement: Separate positive and negative constraints
    # Returns (neg_table, pos_table) for efficient processing
    
    neg_table = {}
    pos_table = {}
    
    for constraint in constraints:
        # Only consider constraints for this specific agent
        if constraint['agent'] == agent:
            timestep = constraint['timestep']
            
            # Separate by type
            if constraint.get('positive', False):
                if timestep not in pos_table:
                    pos_table[timestep] = []
                pos_table[timestep].append(constraint)
            else:
                if timestep not in neg_table:
                    neg_table[timestep] = []
                neg_table[timestep].append(constraint)
    
    return neg_table, pos_table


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


def violates_negative(curr_loc, next_loc, next_time, neg_table):
    """Checks if the move violates a negative constraint"""
    if next_time not in neg_table:
        return False
    
    for c in neg_table[next_time]:
        locs = c['loc']
        if len(locs) == 1:
            # Negative vertex
            if next_loc == locs[0]:
                return True
        elif len(locs) == 2:
            # Negative edge
            if curr_loc == locs[0] and next_loc == locs[1]:
                return True
    
    return False


def violates_positive(curr_loc, next_loc, next_time, pos_table):
    """
    Checks if the move violates a positive constraint.
    If there are positive constraints at this timestep, agent MUST satisfy at least one.
    """
    if next_time not in pos_table:
        return False  # No positive constraint -> no obligation
    
    # There are positives: must satisfy at least one
    for c in pos_table[next_time]:
        locs = c['loc']
        if len(locs) == 1:
            # Positive vertex
            if next_loc == locs[0]:
                return False  # OK, satisfies this positive
        elif len(locs) == 2:
            # Positive edge
            if curr_loc == locs[0] and next_loc == locs[1]:
                return False  # OK, satisfies this positive
    
    # No positive satisfied -> violation
    return True


def is_constrained(curr_loc, next_loc, next_time, neg_table, pos_table):
    ##############################
    # Task 1.2/1.3 + Task 4.1: Improved version with separate tables
    # Checks negative AND positive constraints
    """
    True  -> move from curr_loc to next_loc at next_time violates a constraint
    False -> move is allowed
    """
    
    # Check positives first (priority)
    if violates_positive(curr_loc, next_loc, next_time, pos_table):
        return True
    
    # Then negatives
    if violates_negative(curr_loc, next_loc, next_time, neg_table):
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
    
    # Build constraint tables (separated for efficiency)
    neg_table, pos_table = build_constraint_table(constraints, agent)
    
    # Calculate upper time bound (avoids infinite explorations)
    earliest_goal_ts = max(neg_table.keys()) if neg_table else 0
    earliest_goal_ts = max(earliest_goal_ts, max(pos_table.keys()) if pos_table else 0)
    time_upper_bound = len(my_map) * len(my_map[0]) + earliest_goal_ts
    
    # Add time step to root node (starting at time 0)
    root = {'loc': start_loc, 'g_val': 0, 'h_val': h_value, 'parent': None, 'timestep': 0}
    push_node(open_list, root)
    # Use (location, time) tuple as key for closed_list
    closed_list[(root['loc'], root['timestep'])] = root
    while len(open_list) > 0:
        curr = pop_node(open_list)
        
        # Improvement 1: Cut branches exceeding time_upper_bound
        if curr['timestep'] > time_upper_bound:
            continue
        
        # Task 2.4: Prune nodes that exceed horizon
        if horizon is not None and curr['timestep'] > horizon:
            continue
            
        #############################
        # Improvement 2: Intelligent goal-check
        if curr['loc'] == goal_loc:
            # No constraints -> return immediately
            if not neg_table and not pos_table:
                return get_path(curr)
            
            # Find last constraint
            last_ts = max(
                max(neg_table.keys()) if neg_table else 0,
                max(pos_table.keys()) if pos_table else 0
            )
            
            # Check that "staying at goal" doesn't violate future constraints
            ok = True
            for t in range(curr['timestep'] + 1, last_ts + 1):
                if is_constrained(goal_loc, goal_loc, t, neg_table, pos_table):
                    ok = False
                    break
            
            if ok:
                return get_path(curr)
            # Otherwise, continue exploring
        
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
            
            # Improvement 3: Check constraints with separate tables
            if is_constrained(curr['loc'], child_loc, child_timestep, neg_table, pos_table):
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
        
        # Check constraints for waiting action (with separate tables)
        if not is_constrained(curr['loc'], curr['loc'], wait_timestep, neg_table, pos_table):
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
