import tkinter as tk
import time

class Visualizer:
    def __init__(self, grid_width, grid_height, cell_size=40):
        """
        Initializes the Tkinter window for the 2D grid visualization.
        """
        self.grid_width = grid_width
        self.grid_height = grid_height
        self.cell_size = cell_size
        
        self.width = self.grid_width * self.cell_size
        self.height = self.grid_height * self.cell_size
        
        self.root = tk.Tk()
        self.root.title("Multi-Agent Motion Planning")
        self.root.protocol("WM_DELETE_WINDOW", self.close)
        
        # Center the window on the screen
        window_width = self.width
        window_height = self.height
        screen_width = self.root.winfo_screenwidth()
        screen_height = self.root.winfo_screenheight()
        center_x = int(screen_width/2 - window_width / 2)
        center_y = int(screen_height/2 - window_height / 2)
        self.root.geometry(f'{window_width}x{window_height}+{center_x}+{center_y}')
        
        self.canvas = tk.Canvas(self.root, width=self.width, height=self.height, bg="white")
        self.canvas.pack()
        
        self.running = True
        
        # Pre-defined agent colors for variety
        self.agent_colors = [
            "#3296FF", # Blue
            "#32DC32", # Green
            "#FF9632", # Orange
            "#C832C8", # Purple
            "#32C8C8", # Cyan
            "#C8C832", # Yellow
            "#FF69B4", # Hot Pink
            "#8A2BE2"  # Blue Violet
        ]

    def _draw_grid(self):
        """Draws the background grid lines."""
        for x in range(0, self.width, self.cell_size):
            self.canvas.create_line(x, 0, x, self.height, fill="#E0E0E0")
        for y in range(0, self.height, self.cell_size):
            self.canvas.create_line(0, y, self.width, y, fill="#E0E0E0")

    def render(self, agents_positions, goals_positions, obstacles_positions):
        """
        Updates the canvas with the current state of the environment.
        Call this in your main loop from the controller.
        
        agents_positions: list of (x, y) coordinates for each agent
        goals_positions: list of (x, y) coordinates for each goal
        obstacles_positions: list or set of (x, y) coordinates for obstacles
        """
        if not self.running:
            return

        try:
            self.canvas.delete("all")
            
            # 1. Draw obstacles (Black squares)
            for obs in obstacles_positions:
                x0 = obs[0] * self.cell_size
                y0 = obs[1] * self.cell_size
                x1 = x0 + self.cell_size
                y1 = y0 + self.cell_size
                self.canvas.create_rectangle(x0, y0, x1, y1, fill="black", outline="black")
                
            # 2. Draw grid lines over obstacles
            self._draw_grid()
            
            # 3. Draw tasks/goals (Red circles)
            for goal in goals_positions:
                cx = goal[0] * self.cell_size + self.cell_size / 2
                cy = goal[1] * self.cell_size + self.cell_size / 2
                r = self.cell_size * 0.3
                self.canvas.create_oval(cx - r, cy - r, cx + r, cy + r, fill="red", outline="darkred", width=2)
                
            # 4. Draw agents (Colored circles with ID)
            for i, agent in enumerate(agents_positions):
                color = self.agent_colors[i % len(self.agent_colors)]
                cx = agent[0] * self.cell_size + self.cell_size / 2
                cy = agent[1] * self.cell_size + self.cell_size / 2
                r = self.cell_size * 0.4
                self.canvas.create_oval(cx - r, cy - r, cx + r, cy + r, fill=color, outline="black", width=2)
                
                # Agent ID text in the middle
                font_size = max(8, int(self.cell_size * 0.3))
                self.canvas.create_text(cx, cy, text=str(i), fill="white", font=("Arial", font_size, "bold"))
                
            # Process events to keep window responsive
            self.root.update()
            
        except tk.TclError:
            # Caught if window was closed forcefully during rendering
            self.running = False

    def delay(self, ms):
        """
        Helper function to pause execution while keeping the GUI responsive.
        Replaces time.sleep() which would freeze the window.
        """
        if self.running:
            try:
                time_start = time.time()
                while time.time() - time_start < ms / 1000.0 and self.running:
                    self.root.update()
                    time.sleep(0.01)
            except tk.TclError:
                self.running = False

    def keep_open(self):
        """
        Keeps the window open at the end of the simulation until the user closes it.
        """
        print("Simulation complete. Close the window to exit.")
        while self.running:
            try:
                self.root.update()
                time.sleep(0.05)
            except tk.TclError:
                self.running = False

    def close(self):
        """Safely destroy the Tkinter window."""
        self.running = False
        try:
            self.root.destroy()
        except tk.TclError:
            pass

if __name__ == "__main__":
    # Test the Visualizer independently
    grid_w, grid_h = 10, 10
    viz = Visualizer(grid_w, grid_h, cell_size=50)
    
    test_obstacles = {(2, 2), (2, 3), (2, 4), (5, 5), (6, 5), (7, 5)}
    test_goals = [(8, 8), (1, 8)]
    
    # Simulate a basic movement for testing
    for step in range(10):
        if not viz.running:
            break
        test_agents = [(step, 1), (8 - step, 6)]
        viz.render(test_agents, test_goals, test_obstacles)
        viz.delay(300) # 300 ms delay between frames
        
    viz.keep_open()