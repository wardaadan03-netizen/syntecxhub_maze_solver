# Maze Solver using A* Search Algorithm

An efficient maze solving implementation using the A* search algorithm with multiple heuristic options.

## 🎯 Features

- **A* Search Algorithm** with two heuristic options:
  - Manhattan Distance (optimal for 4-directional movement)
  - Euclidean Distance
- **Multiple Maze Input Methods**:
  - 2D list representation
  - Text file import
  - Random maze generation
- **Visualization**:
  - Console-based step-by-step visualization
  - Matplotlib-based GUI visualization (optional)
- **Comprehensive Statistics**:
  - Nodes expanded
  - Path length
  - Search time
- **Edge Cases Handled**:
  - Unreachable goals
  - Invalid start/goal positions
  - Empty mazes

## 📦 Installation

```bash
# Clone the repository
git clone https://github.com/yourusername/maze-solver.git
cd maze-solver

# Install dependencies
pip install -r requirements.txt

Quick Start
python
from maze_solver import MazeSolver

# Define your maze
maze = [
    ['S', ' ', ' ', '#', ' '],
    ['#', '#', ' ', '#', ' '],
    [' ', ' ', ' ', ' ', ' '],
    [' ', '#', '#', '#', ' '],
    [' ', ' ', ' ', ' ', 'G']
]

# Create solver and find path
solver = MazeSolver(maze, start=(0, 0), goal=(4, 4))
path = solver.solve(heuristic='manhattan')

# Print results
solver.print_stats()
📊 Maze Format
S - Start position

G - Goal position

# - Wall/Obstacle

 (space) - Open path

🎨 Visualization Options
Console Visualization
python
solver.visualize_maze()          # Show original maze
solver._visualize_search()       # Show search progress
Matplotlib Visualization (requires matplotlib)
python
solver.visualize_matplotlib(show_explored=True, show_path=True)
📝 Examples
Run the included examples:

bash
python maze_solver.py
Or create your own maze:

python
from maze_solver import create_random_maze, MazeSolver

# Generate random maze
maze = create_random_maze(rows=10, cols=10, wall_prob=0.25)
solver = MazeSolver(maze, start=(0, 0), goal=(9, 9))
path = solver.solve(heuristic='manhattan')
🧪 Running Tests
bash
# Run all tests
pytest tests/

# Run with coverage
pytest tests/ --cov=maze_solver
📈 Performance
Maze Size	Nodes Expanded	Path Length	Time (ms)
10x10	~50-200	10-30	< 1
50x50	~500-2000	50-150	~10
100x100	~2000-8000	100-300	~50
🤝 Contributing
Fork the repository

Create a feature branch

Commit your changes

Push to the branch

Open a Pull Request

📄 License
MIT License - see LICENSE file for details

📚 Resources
A* Search Algorithm - Wikipedia

Introduction to A* - Red Blob Games

🐛 Bug Reports
Please open an issue on GitHub with:

Description of the problem

Steps to reproduce

Expected vs actual behavior

Python version and OS