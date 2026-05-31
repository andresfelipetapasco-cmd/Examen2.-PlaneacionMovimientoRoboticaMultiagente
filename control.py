import time
from algorithm import multi_agent_pathfinding
from gui import Visualizer

def main():
    print("="*40)
    print(" Multi-Agent Motion Planning Controller ")
    print("="*40)
    
    # 1. Initialize the grid environment
    grid_size = (15, 15)
    
    # Create some obstacles (A horizontal wall with two narrow gaps to force agent interaction)
    obstacles = set()
    for x in range(1, 14):
        if x not in (5, 9):  # Gaps at x=5 and x=9
            obstacles.add((x, 7))
            
    # Add a few random blocks
    obstacles.update({(2, 2), (12, 2), (7, 11), (7, 12)})

    # 2. Place the agents and tasks (goals)
    # Start agents on one side of the wall
    agents = [(1, 1), (3, 1), (7, 1), (11, 1), (13, 1)]
    # Place goals on the other side, purposely scrambled so their optimal paths cross
    goals = [(13, 13), (11, 13), (7, 13), (3, 13), (1, 13)]
    
    print("\n[1] Environment initialized.")
    print(f"    Grid Size: {grid_size[0]}x{grid_size[1]}")
    print(f"    Number of Agents/Goals: {len(agents)}")
    print(f"    Obstacles count: {len(obstacles)}")
    
    print("\n[2] Calculating optimal task assignment and collision-free paths...")
    start_time = time.time()
    
    # 3. Call algorithm.py
    results = multi_agent_pathfinding(agents, goals, grid_size, obstacles, max_time=200)
    
    elapsed_time = time.time() - start_time
    
    if not results or any(not res for res in results):
        print("Error: Could not find paths for all agents. The environment might be impossible to navigate.")
        return

    # Extract maximum time to know how long the animation should run
    max_time_steps = 0
    total_cost_J = 0
    assigned_goals = []
    
    for idx, res in enumerate(results):
        path = res['path']
        path_length = len(path)
        cost = path_length - 1  # Cost is the number of steps taken
        total_cost_J += cost
        assigned_goals.append(res['goal'])
        
        if path_length > max_time_steps:
            max_time_steps = path_length
            
        print(f"    Agent {idx} assigned to Goal {res['goal']} | Path Cost: {cost}")

    print(f"\n    Pathfinding completed in {elapsed_time:.3f} seconds!")
    print(f"    Simulation will run for {max_time_steps} time steps.")
    
    # Print the requested final optimization cost J
    print("\n" + "="*40)
    print(f" FINAL OPTIMIZATION COST (J) = {total_cost_J}")
    print("="*40)
    
    print("\n[3] Starting simulation visualization...")
    
    # 4. Initialize GUI
    viz = Visualizer(grid_size[0], grid_size[1], cell_size=40)
    
    # Give the user a moment to see the initial state before moving
    viz.render(agents, assigned_goals, obstacles)
    viz.delay(1000)
    
    # 5. Animate step-by-step
    for t in range(max_time_steps):
        if not viz.running:
            print("Visualization closed early.")
            break
            
        current_positions = []
        for res in results:
            path = res['path']
            # If the agent has reached its goal, it stays at its last position
            if t < len(path):
                current_positions.append(path[t][0]) # path[t] is (position, time)
            else:
                current_positions.append(path[-1][0])
                
        # Render the current frame
        viz.render(current_positions, assigned_goals, obstacles)
        
        # Delay for smooth animation
        viz.delay(200) # 200 ms per step
        
    print("\nSimulation animation finished!")
    
    # Keep the window open until the user closes it manually
    viz.keep_open()

if __name__ == "__main__":
    main()
