import heapq
import itertools

try:
    from scipy.optimize import linear_sum_assignment
    HAS_SCIPY = True
except ImportError:
    HAS_SCIPY = False

class Node:
    def __init__(self, position, time, g, h, parent=None):
        self.position = position
        self.time = time
        self.g = g
        self.h = h
        self.f = g + h
        self.parent = parent

    def __lt__(self, other):
        return self.f < other.f

def get_heuristic(pos1, pos2):
    """Manhattan distance heuristic for grid-based pathfinding."""
    return abs(pos1[0] - pos2[0]) + abs(pos1[1] - pos2[1])

def get_neighbors(pos, grid_size, obstacles):
    """Returns valid neighboring positions, including a 'wait in place' action."""
    x, y = pos
    neighbors = [(x, y), (x+1, y), (x-1, y), (x, y+1), (x, y-1)]
    valid = []
    for nx, ny in neighbors:
        if 0 <= nx < grid_size[0] and 0 <= ny < grid_size[1]:
            if (nx, ny) not in obstacles:
                valid.append((nx, ny))
    return valid

def standard_a_star(start, goal, grid_size, obstacles):
    """Standard A* search used strictly to compute distances for task assignment."""
    open_set = []
    heapq.heappush(open_set, Node(start, 0, 0, get_heuristic(start, goal)))
    closed_set = set()
    
    while open_set:
        current = heapq.heappop(open_set)
        
        if current.position == goal:
            return current.g
            
        if current.position in closed_set:
            continue
            
        closed_set.add(current.position)
        
        for neighbor_pos in get_neighbors(current.position, grid_size, obstacles):
            if neighbor_pos not in closed_set:
                g = current.g + 1
                h = get_heuristic(neighbor_pos, goal)
                heapq.heappush(open_set, Node(neighbor_pos, 0, g, h))
                
    return float('inf')

def assign_agents_to_goals(agents, goals, grid_size, obstacles):
    """
    Optimizes the assignment of agents to goals.
    Minimizes the objective function J = sum(distance from agent_i to task_j).
    Uses the Hungarian algorithm (via scipy) for optimal global assignment.
    """
    if len(agents) != len(goals):
        raise ValueError("The number of agents and goals must match for 1:1 assignment.")
        
    num_agents = len(agents)
    cost_matrix = [[0 for _ in range(num_agents)] for _ in range(num_agents)]
    
    for i, agent in enumerate(agents):
        for j, goal in enumerate(goals):
            cost_matrix[i][j] = standard_a_star(agent, goal, grid_size, obstacles)
            
    if HAS_SCIPY:
        row_ind, col_ind = linear_sum_assignment(cost_matrix)
        assignment = [(agents[i], goals[col_ind[i]]) for i in range(num_agents)]
    else:
        # Fallback: Greedy assignment if scipy is unavailable
        print("Warning: scipy library not found. Falling back to greedy assignment.")
        assignment = []
        unassigned_goals = set(goals)
        for i, agent in enumerate(agents):
            best_goal = None
            best_cost = float('inf')
            for j, goal in enumerate(goals):
                if goal in unassigned_goals and cost_matrix[i][j] < best_cost:
                    best_cost = cost_matrix[i][j]
                    best_goal = goal
            assignment.append((agent, best_goal))
            if best_goal:
                unassigned_goals.remove(best_goal)
                
    return assignment

def space_time_a_star(start, goal, grid_size, obstacles, vertex_reservations, edge_reservations, max_time=100):
    """
    A* search in the space-time domain (Cooperative A*).
    Nodes are expanded not just geographically but temporally to avoid dynamic obstacles (other agents).
    """
    open_set = []
    heapq.heappush(open_set, Node(start, 0, 0, get_heuristic(start, goal)))
    closed_set = set() # Stores (position, time)
    
    while open_set:
        current = heapq.heappop(open_set)
        
        # Check if goal is reached and safe to stay indefinitely
        if current.position == goal:
            safe_to_stay = True
            for t in range(current.time, max_time):
                if (goal, t) in vertex_reservations:
                    safe_to_stay = False
                    break
            if safe_to_stay:
                path = []
                curr = current
                while curr:
                    path.append((curr.position, curr.time))
                    curr = curr.parent
                return path[::-1] # Return start-to-goal path
                
        state = (current.position, current.time)
        if state in closed_set:
            continue
        closed_set.add(state)
        
        if current.time >= max_time - 1:
            continue # Time limit reached
            
        next_time = current.time + 1
        for neighbor_pos in get_neighbors(current.position, grid_size, obstacles):
            # 1. Vertex collision check: prevents two agents from occupying the same cell at the same time
            if (neighbor_pos, next_time) in vertex_reservations:
                continue
                
            # 2. Edge collision check: prevents two agents from swapping adjacent positions simultaneously
            # (If another agent traveled from neighbor_pos to current.position at next_time)
            if ((neighbor_pos, current.position), next_time) in edge_reservations:
                continue
                
            neighbor_state = (neighbor_pos, next_time)
            if neighbor_state not in closed_set:
                g = current.g + 1
                h = get_heuristic(neighbor_pos, goal)
                heapq.heappush(open_set, Node(neighbor_pos, next_time, g, h, current))
                
    return None # No valid path found within max_time

def multi_agent_pathfinding(agents, goals, grid_size, obstacles, max_time=100):
    """
    Solves Multi-Agent Motion Planning using a two-step approach:
    1. Optimal Task Assignment using bipartite matching.
    2. Decoupled Cooperative A* for collision-free routing.
    """
    # Phase 1: Assign tasks
    assignment = assign_agents_to_goals(agents, goals, grid_size, obstacles)
    
    vertex_reservations = set()
    edge_reservations = set()
    paths = []
    
    # Phase 2: Plan paths sequentially while avoiding previously planned paths
    for i, (start, goal) in enumerate(assignment):
        path = space_time_a_star(start, goal, grid_size, obstacles, vertex_reservations, edge_reservations, max_time)
        
        if path is None:
            print(f"Agent {i} could not find a path from {start} to {goal}")
            paths.append([])
            continue
            
        paths.append({
            'agent_start': start,
            'goal': goal,
            'path': path
        })
        
        # Add the resolved path to reservations
        for step in range(len(path)):
            pos, t = path[step]
            vertex_reservations.add((pos, t))
            
            if step > 0:
                prev_pos, prev_t = path[step-1]
                # Store the traversal direction so others can't traverse oppositely
                edge_reservations.add(((prev_pos, pos), t))
                
        # Agent remains at the goal location for the rest of the time
        final_time = path[-1][1]
        for t in range(final_time + 1, max_time):
            vertex_reservations.add((goal, t))
            
    return paths

if __name__ == "__main__":
    # Test simulation setup
    grid = (5, 5)
    obs = {(1, 1), (2, 2), (3, 3)}
    
    # We have 2 agents that need to cross each other's paths
    agent_starts = [(0, 0), (4, 0)]
    agent_goals = [(4, 4), (0, 4)]
    
    print("Initializing Multi-Agent Pathfinding...")
    results = multi_agent_pathfinding(agent_starts, agent_goals, grid, obs, max_time=50)
    
    for idx, res in enumerate(results):
        if res:
            print(f"\nAgent {idx} assigned to goal {res['goal']}")
            print(f"Path steps (Position, Time):")
            for step in res['path']:
                print(f"  {step}")
