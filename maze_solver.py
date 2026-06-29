"""
Maze Solver using A* Search Algorithm
=====================================
This implementation includes:
- Maze representation with start, goal, and walls
- A* search with Manhattan and Euclidean heuristics
- Path reconstruction
- Unreachable case handling
- Console visualization with animation
- Matplotlib visualization (optional)

Author: AI Assistant
"""

import heapq
import math
import time
import random
from typing import List, Tuple, Optional, Set, Dict
from dataclasses import dataclass, field


@dataclass(order=True)
class Node:
    """A* search node with priority queue ordering."""
    priority: float
    row: int = field(compare=False)
    col: int = field(compare=False)
    g_cost: float = field(compare=False)
    h_cost: float = field(compare=False)
    parent: Optional['Node'] = field(compare=False, default=None)


class MazeSolver:
    """A* maze solver with multiple heuristic options."""
    
    def __init__(self, grid: List[List[str]], start: Tuple[int, int], goal: Tuple[int, int]):
        """
        Initialize maze solver.
        
        Args:
            grid: 2D list where ' ' = open, '#' = wall, 'S' = start, 'G' = goal
            start: (row, col) tuple for start position
            goal: (row, col) tuple for goal position
        """
        self.grid = grid
        self.start = start
        self.goal = goal
        self.rows = len(grid)
        self.cols = len(grid[0]) if self.rows > 0 else 0
        
        # Search statistics
        self.nodes_expanded = 0
        self.path_length = 0
        self.path: List[Tuple[int, int]] = []
        self.explored: Set[Tuple[int, int]] = set()
        self.search_path: List[Tuple[int, int]] = []  # All nodes visited during search
        
    def is_valid(self, row: int, col: int) -> bool:
        """Check if position is within grid bounds and not a wall."""
        return (0 <= row < self.rows and 0 <= col < self.cols and 
                self.grid[row][col] != '#')
    
    def manhattan_distance(self, row: int, col: int) -> float:
        """Manhattan distance heuristic."""
        return abs(row - self.goal[0]) + abs(col - self.goal[1])
    
    def euclidean_distance(self, row: int, col: int) -> float:
        """Euclidean distance heuristic."""
        return math.sqrt((row - self.goal[0])**2 + (col - self.goal[1])**2)
    
    def get_neighbors(self, row: int, col: int) -> List[Tuple[int, int]]:
        """Get valid neighboring positions (4-directional movement)."""
        neighbors = []
        for dr, dc in [(-1, 0), (1, 0), (0, -1), (0, 1)]:  # Up, Down, Left, Right
            nr, nc = row + dr, col + dc
            if self.is_valid(nr, nc):
                neighbors.append((nr, nc))
        return neighbors
    
    def reconstruct_path(self, goal_node: Node) -> List[Tuple[int, int]]:
        """Reconstruct path from start to goal using parent pointers."""
        path = []
        current = goal_node
        while current:
            path.append((current.row, current.col))
            current = current.parent
        path.reverse()
        self.path = path
        self.path_length = len(path) - 1  # Number of steps
        return path
    
    def solve(self, heuristic: str = 'manhattan') -> Optional[List[Tuple[int, int]]]:
        """
        Solve maze using A* search.
        
        Args:
            heuristic: 'manhattan' or 'euclidean'
            
        Returns:
            List of (row, col) tuples representing path, or None if unreachable
        """
        # Reset search state
        self.nodes_expanded = 0
        self.explored = set()
        self.search_path = []
        self.path = []
        
        # Select heuristic function
        h_func = self.manhattan_distance if heuristic == 'manhattan' else self.euclidean_distance
        
        start_row, start_col = self.start
        goal_row, goal_col = self.goal
        
        # Check if start or goal is a wall
        if not self.is_valid(start_row, start_col) or not self.is_valid(goal_row, goal_col):
            print("Error: Start or goal position is a wall!")
            return None
        
        # Initialize start node
        start_h = h_func(start_row, start_col)
        start_node = Node(priority=start_h, row=start_row, col=start_col, 
                         g_cost=0, h_cost=start_h)
        
        # Priority queue: (f_cost, counter, node)
        open_heap = [(start_node.priority, 0, start_node)]
        counter = 1
        
        # Tracking visited nodes with best g_cost
        g_score: Dict[Tuple[int, int], float] = {(start_row, start_col): 0}
        
        # For tracking explored nodes (for visualization)
        self.explored.add((start_row, start_col))
        self.search_path.append((start_row, start_col))
        
        print(f"\n🔍 Starting A* Search with {heuristic.capitalize()} heuristic...")
        print(f"Start: {self.start}, Goal: {self.goal}")
        
        while open_heap:
            _, _, current = heapq.heappop(open_heap)
            current_pos = (current.row, current.col)
            
            # Skip if we already found a better path to this node
            if current_pos in g_score and current.g_cost > g_score[current_pos]:
                continue
            
            self.nodes_expanded += 1
            
            # Visualize progress (every 50 nodes)
            if self.nodes_expanded % 50 == 0:
                self._visualize_search(step_by_step=False)
            
            # Goal check
            if current_pos == self.goal:
                print(f"\n✅ Goal reached! Nodes expanded: {self.nodes_expanded}")
                path = self.reconstruct_path(current)
                self._visualize_search(step_by_step=False)
                return path
            
            # Explore neighbors
            for nr, nc in self.get_neighbors(current.row, current.col):
                neighbor_pos = (nr, nc)
                
                # Calculate new g_cost (movement cost = 1)
                new_g = current.g_cost + 1
                
                # If this path is better than previously recorded
                if neighbor_pos not in g_score or new_g < g_score[neighbor_pos]:
                    # Calculate heuristic
                    h_cost = h_func(nr, nc)
                    f_cost = new_g + h_cost
                    
                    # Create neighbor node
                    neighbor_node = Node(priority=f_cost, row=nr, col=nc,
                                       g_cost=new_g, h_cost=h_cost, parent=current)
                    
                    # Add to open set
                    heapq.heappush(open_heap, (f_cost, counter, neighbor_node))
                    counter += 1
                    
                    # Update tracking
                    g_score[neighbor_pos] = new_g
                    
                    # Track for visualization
                    if neighbor_pos not in self.explored:
                        self.explored.add(neighbor_pos)
                        self.search_path.append(neighbor_pos)
        
        # No path found
        print(f"\n❌ No path found! Nodes expanded: {self.nodes_expanded}")
        self._visualize_search(step_by_step=False)
        return None
    
    def _visualize_search(self, step_by_step: bool = False):
        """Console visualization of the search process."""
        # Create a copy of the grid for visualization
        viz = [list(row) for row in self.grid]
        
        # Mark explored nodes (except start and goal)
        for r, c in self.explored:
            if (r, c) != self.start and (r, c) != self.goal:
                if viz[r][c] not in ['S', 'G']:
                    viz[r][c] = '.'
        
        # Mark path if exists
        for r, c in self.path:
            if (r, c) != self.start and (r, c) != self.goal:
                viz[r][c] = '*'
        
        # Print the maze
        print("\n" + "=" * (self.cols + 2))
        for row in viz:
            print("|" + "".join(row) + "|")
        print("=" * (self.cols + 2))
        print(f"Explored: {len(self.explored)}, Path length: {self.path_length}")
        
        if step_by_step:
            time.sleep(0.05)  # Slow down for visualization
    
    def visualize_maze(self):
        """Display the original maze."""
        print("\n" + "=" * (self.cols + 2))
        for row in self.grid:
            print("|" + "".join(row) + "|")
        print("=" * (self.cols + 2))
    
    def print_stats(self):
        """Print search statistics."""
        print("\n📊 Search Statistics:")
        print(f"  Nodes expanded: {self.nodes_expanded}")
        print(f"  Path length: {self.path_length} steps")
        print(f"  Path found: {'Yes' if self.path else 'No'}")
        if self.path:
            print(f"  Path: {self.path}")
    
    def visualize_matplotlib(self, show_explored: bool = True, show_path: bool = True):
        """
        Visualize maze and search results using matplotlib.
        
        Requires matplotlib to be installed.
        """
        try:
            import matplotlib.pyplot as plt
            import numpy as np
        except ImportError:
            print("Matplotlib not installed. Skipping visualization.")
            return
        
        # Create color map
        grid_vis = np.zeros((self.rows, self.cols, 3))
        
        # Color mapping
        for r in range(self.rows):
            for c in range(self.cols):
                if self.grid[r][c] == '#':
                    grid_vis[r, c] = [0, 0, 0]  # Wall - black
                elif (r, c) == self.start:
                    grid_vis[r, c] = [0, 1, 0]  # Start - green
                elif (r, c) == self.goal:
                    grid_vis[r, c] = [1, 0, 0]  # Goal - red
                else:
                    grid_vis[r, c] = [1, 1, 1]  # Open - white
        
        fig, ax = plt.subplots(figsize=(10, 10))
        
        # Show explored nodes if requested
        if show_explored and self.explored:
            for r, c in self.explored:
                if (r, c) != self.start and (r, c) != self.goal:
                    grid_vis[r, c] = [0.8, 0.8, 0.2]  # Explored - light yellow
        
        # Show path if requested
        if show_path and self.path:
            for r, c in self.path:
                if (r, c) != self.start and (r, c) != self.goal:
                    grid_vis[r, c] = [0.2, 0.8, 0.8]  # Path - cyan
        
        ax.imshow(grid_vis, interpolation='nearest')
        ax.set_xticks(range(self.cols))
        ax.set_yticks(range(self.rows))
        ax.grid(True, alpha=0.3)
        ax.set_title(f"Maze Solver - A* Search\n"
                    f"Path length: {self.path_length} steps | "
                    f"Nodes expanded: {self.nodes_expanded}")
        
        plt.tight_layout()
        plt.show()


def create_random_maze(rows: int = 10, cols: int = 10, wall_prob: float = 0.3) -> List[List[str]]:
    """Generate a random maze with start and goal."""
    import random
    
    # Create grid with walls
    grid = []
    for r in range(rows):
        row = []
        for c in range(cols):
            if random.random() < wall_prob:
                row.append('#')
            else:
                row.append(' ')
        grid.append(row)
    
    # Place start and goal (ensure they're not walls)
    start = (0, 0)
    goal = (rows - 1, cols - 1)
    
    grid[start[0]][start[1]] = 'S'
    grid[goal[0]][goal[1]] = 'G'
    
    # Ensure start and goal are open
    if grid[start[0]][start[1]] == '#':
        grid[start[0]][start[1]] = 'S'
    if grid[goal[0]][goal[1]] == '#':
        grid[goal[0]][goal[1]] = 'G'
    
    return grid


def main():
    """Main function to demonstrate the maze solver."""
    
    # Example 1: Simple maze
    print("=" * 50)
    print("EXAMPLE 1: Simple Maze")
    print("=" * 50)
    
    simple_maze = [
        ['S', ' ', ' ', '#', ' '],
        ['#', '#', ' ', '#', ' '],
        [' ', ' ', ' ', ' ', ' '],
        [' ', '#', '#', '#', ' '],
        [' ', ' ', ' ', ' ', 'G']
    ]
    
    solver1 = MazeSolver(simple_maze, (0, 0), (4, 4))
    solver1.visualize_maze()
    
    # Solve with Manhattan heuristic
    path1 = solver1.solve(heuristic='manhattan')
    solver1.print_stats()
    
    # Solve with Euclidean heuristic
    print("\n" + "-" * 30)
    path1_e = solver1.solve(heuristic='euclidean')
    solver1.print_stats()
    
    # Example 2: Unreachable maze
    print("\n" + "=" * 50)
    print("EXAMPLE 2: Unreachable Maze")
    print("=" * 50)
    
    unreachable_maze = [
        ['S', ' ', '#', ' ', ' '],
        [' ', ' ', '#', ' ', ' '],
        [' ', ' ', '#', ' ', ' '],
        [' ', ' ', '#', ' ', ' '],
        [' ', ' ', '#', ' ', 'G']
    ]
    
    solver2 = MazeSolver(unreachable_maze, (0, 0), (4, 4))
    solver2.visualize_maze()
    path2 = solver2.solve(heuristic='manhattan')
    solver2.print_stats()
    
    # Example 3: Random maze
    print("\n" + "=" * 50)
    print("EXAMPLE 3: Random Maze")
    print("=" * 50)
    
    random.seed(42)  # For reproducible results
    random_maze = create_random_maze(rows=8, cols=8, wall_prob=0.25)
    random_maze[0][0] = 'S'
    random_maze[7][7] = 'G'
    
    solver3 = MazeSolver(random_maze, (0, 0), (7, 7))
    solver3.visualize_maze()
    
    # Solve with Manhattan heuristic
    path3 = solver3.solve(heuristic='manhattan')
    solver3.print_stats()
    
    # Optional: Matplotlib visualization (uncomment if you have matplotlib)
    # solver3.visualize_matplotlib(show_explored=True, show_path=True)
    
    # Example 4: Custom maze with obstacles
    print("\n" + "=" * 50)
    print("EXAMPLE 4: Maze with Multiple Paths")
    print("=" * 50)
    
    complex_maze = [
        ['S', ' ', ' ', ' ', '#', ' ', ' ', ' '],
        [' ', '#', '#', ' ', '#', ' ', '#', ' '],
        [' ', ' ', ' ', ' ', ' ', ' ', '#', ' '],
        [' ', '#', '#', '#', '#', ' ', '#', ' '],
        [' ', ' ', ' ', ' ', ' ', ' ', ' ', ' '],
        [' ', '#', '#', '#', ' ', '#', '#', ' '],
        [' ', ' ', ' ', ' ', ' ', ' ', ' ', ' '],
        [' ', '#', '#', '#', '#', '#', ' ', 'G']
    ]
    
    solver4 = MazeSolver(complex_maze, (0, 0), (7, 7))
    solver4.visualize_maze()
    
    path4 = solver4.solve(heuristic='manhattan')
    solver4.print_stats()
    
    # Uncomment for matplotlib visualization
    # solver4.visualize_matplotlib(show_explored=True, show_path=True)


if __name__ == "__main__":
    main()