import time
from algorithm import multi_agent_pathfinding

def validate_paths(paths_data):
    """
    Validates the generated paths for a multi-agent system.
    Returns (is_valid, message).
    """
    if not paths_data or any(not p for p in paths_data):
        return False, "Missing paths. One or more agents failed to find a route."
        
    max_time = max(len(p['path']) for p in paths_data)
    positions_at_time = []
    
    for t in range(max_time):
        current_positions = {} # Maps position -> agent_index
        step_positions = []
        
        for i, res in enumerate(paths_data):
            path = res['path']
            # If agent has reached the goal, its physical body stays there indefinitely
            pos = path[t][0] if t < len(path) else path[-1][0]
            step_positions.append(pos)
            
            # 1. Vertex collision check (Two agents occupying the same cell at the same time)
            if pos in current_positions:
                return False, f"Vertex collision at t={t} on cell {pos} between Agents {current_positions[pos]} and {i}."
            current_positions[pos] = i
            
        positions_at_time.append(step_positions)
        
        # 2. Edge collision check (Two agents simultaneously swapping adjacent positions)
        if t > 0:
            for i in range(len(paths_data)):
                for j in range(i + 1, len(paths_data)):
                    # Check if i and j swapped positions
                    if positions_at_time[t-1][i] == positions_at_time[t][j] and \
                       positions_at_time[t-1][j] == positions_at_time[t][i]:
                        return False, f"Edge collision (swap) between Agents {i} and {j} at t={t}."
                        
    return True, "No collisions detected. Paths are completely valid."

def run_test(scenario_name, grid_size, agents, goals, obstacles):
    """
    Runs a single simulation scenario, tracks metrics, and validates paths.
    """
    print(f"\n{'='*50}")
    print(f" {scenario_name}")
    print(f"{'='*50}")
    print(f"    Grid Size: {grid_size[0]}x{grid_size[1]}")
    print(f"    Agents Count: {len(agents)}")
    print(f"    Obstacles Count: {len(obstacles)}")
    
    start_time = time.time()
    
    # Increase max_time slightly for larger grids to ensure convergence
    results = multi_agent_pathfinding(agents, goals, grid_size, obstacles, max_time=300)
    
    elapsed = time.time() - start_time
    
    print("-" * 50)
    if not results or any(not p for p in results):
        print(f"Status: FAILED (Could not find collision-free paths)")
        print(f"Time Taken: {elapsed:.4f} seconds")
        return
        
    # Calculate execution metrics
    max_steps = max(len(res['path']) for res in results)
    cost_j = sum(len(res['path']) - 1 for res in results)
    
    # Validate the generated paths mathematically
    is_valid, validation_msg = validate_paths(results)
    
    print(f"Status:         {'[SUCCESS]' if is_valid else '[FAILED - INVALID PATHS]'} ")
    print(f"Validation:     {validation_msg}")
    print(f"Time Taken:     {elapsed:.4f} seconds")
    print(f"Max Time Steps: {max_steps}")
    print(f"Cost (J):       {cost_j}")
    print("-" * 50)

def test_scenario_1():
    # Scenario 1: Small open grid, basic crossing
    grid_size = (5, 5)
    agents = [(0, 0), (4, 0)]
    goals = [(4, 4), (0, 4)]
    obstacles = set()
    run_test("Scenario 1: Small Open Grid", grid_size, agents, goals, obstacles)

def test_scenario_2():
    # Scenario 2: Medium grid, 4 agents swapping corners around a central cross structure
    grid_size = (10, 10)
    agents = [(1, 1), (1, 8), (8, 1), (8, 8)]
    goals = [(8, 8), (8, 1), (1, 8), (1, 1)] 
    
    # Build a cross-shaped obstacle
    obstacles = {(4, i) for i in range(2, 8)} | {(i, 4) for i in range(2, 8)}
    obstacles.discard((4, 4)) # Open the center of the cross for chaos
    
    run_test("Scenario 2: Medium Grid (Corner Swap & Center Chaos)", grid_size, agents, goals, obstacles)

def test_scenario_3():
    # Scenario 3: Large grid, 8 agents, traversing through two bottleneck walls
    grid_size = (20, 20)
    agents = [(2, i*2) for i in range(1, 9)]  # Left side
    goals = [(17, i*2+1) for i in range(1, 9)] # Right side
    
    obstacles = set()
    # Create two massive walls with tiny bottleneck gaps
    for y in range(0, 20):
        if y not in (5, 10, 15):
            obstacles.add((7, y))   # Wall 1
            obstacles.add((13, y))  # Wall 2
            
    run_test("Scenario 3: Large Grid (Double Bottleneck)", grid_size, agents, goals, obstacles)

if __name__ == "__main__":
    print("\nStarting Multi-Agent Pathfinding Automated Test Suite...")
    test_scenario_1()
    test_scenario_2()
    test_scenario_3()
    print("\nAll test scenarios completed.")
