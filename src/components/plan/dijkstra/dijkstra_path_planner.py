"""
dijkstra_path_planning.py

Author: Ashish Varma
"""

import numpy as np
import matplotlib.pyplot as plt
import heapq
import matplotlib.animation as anm
import numpy as np
import sys
from pathlib import Path
from matplotlib.colors import ListedColormap

abs_dir_path = str(Path(__file__).absolute().parent)
relative_path = "/../../../components/"
relative_simulations = "/../../../simulations/"


sys.path.append(abs_dir_path + relative_path + "visualization")
sys.path.append(abs_dir_path + relative_path + "state")
sys.path.append(abs_dir_path + relative_path + "obstacle")
sys.path.append(abs_dir_path + relative_path + "plan/dijkstra")
sys.path.append(abs_dir_path + relative_path + "mapping/grid")
sys.path.append(abs_dir_path + relative_path + "common")




from save_gif import is_save_gif_enabled
from state import State
from obstacle import Obstacle
from obstacle_list import ObstacleList
from binary_occupancy_grid import BinaryOccupancyGrid
from min_max import MinMax
import json





class DijkstraPathPlanner:
    def __init__(self, start, goal, map_file, x_lim=None, y_lim=None, path_filename=None, gif_name=None):
        """
        Initialize the Dijkstra planner, then run the search and visualize it.
        Args:
            start: (x, y) tuple for the start position in world coordinates [m].
            goal: (x, y) tuple for the goal position in world coordinates [m].
            map_file: Path to the occupancy grid file. ".npy", ".json" and
                ".png" (binarized at 0.5) are accepted. In the grid, 0 is a
                free cell and a non-zero value is an obstacle.
            x_lim: MinMax of the grid's x range in world coordinates [m]. The
                cell size is derived from it, so this is required even though
                it defaults to None: resolution = (x_max - x_min) / columns.
            y_lim: MinMax of the grid's y range in world coordinates [m], also
                required. Cells are assumed square, so the same resolution is
                reused on y.
            path_filename: Path of the json file the sparse path is written
                to. Required as well: once the goal is reached, save_path()
                calls Path() on it, which raises TypeError on None.
            gif_name: Path of the gif file the search animation is saved to.
                When it is None there is no visualization at all. With
                --save-gif on the command line the animation is saved to that
                path and not shown; without it the animation is shown with
                plt.show() and nothing is written (common/save_gif.py).
        """
        self.start = start
        self.goal = goal
        self.explored_nodes = []
        self.grid = self.load_grid_from_file(map_file)
        x_min, x_max = x_lim.min_value(), x_lim.max_value()
        y_min, y_max = y_lim.min_value(), y_lim.max_value()
        self.resolution = (x_max - x_min) / self.grid.shape[1]  # Width of each cell
        self.x_range = np.arange(x_min, x_max, self.resolution)
        self.y_range = np.arange(y_min, y_max, self.resolution)
        self.path = []
        self.path_filename = path_filename
        self.search()
        self.visualize_search(gif_name)

    def load_grid_from_file(self, file_path):
        """
        Load a grid from a file and convert it to a numpy array.
        Args:
            file_path: Path to the file containing the grid data.
        Returns:
            grid: A numpy array representing the grid.
        """
        file_extension = Path(file_path).suffix

        if file_extension == '.npy':
            grid = np.load(file_path)
        elif file_extension == '.png':
            grid = plt.imread(file_path)
            if grid.ndim == 3:  # If the image has color channels, convert to grayscale
                grid = np.mean(grid, axis=2)
            grid = (grid > 0.5).astype(int)  # Binarize the image
        elif file_extension == '.json':
            with open(file_path, 'r') as f:
                grid_data = json.load(f)
            grid = np.array(grid_data)
        else:
            raise ValueError(f"Unsupported file format: {file_extension}")

        return grid

    def is_valid(self, x, y):
        """
        Check if a grid cell is within bounds and not an obstacle.
        x is the column index and y the row index of the grid, so the grid is read as self.grid[y, x].
        """
        # Check if indices are within bounds and not an obstacle
        return (0 <= x < self.grid.shape[1] and
                0 <= y < self.grid.shape[0] and
                self.grid[y, x] == 0)

    def search(self):
        start_idx = (int((self.start[0] - self.x_range[0]) /self.resolution),
                     int((self.start[1] - self.y_range[0]) /self.resolution))
        goal_idx = (int((self.goal[0] - self.x_range[0]) /self.resolution),
                    int((self.goal[1] - self.y_range[0]) /self.resolution))

        open_list = []
        heapq.heappush(open_list, (0, start_idx))
        came_from = {}
        cost_so_far = {start_idx: 0}

        print(f"Start: {start_idx}, Goal: {goal_idx}")
        while open_list:
            _, current = heapq.heappop(open_list)
            self.explored_nodes.append(current)
            if current == goal_idx:
                print(f"Goal found at: {current}")
                self.path = self.reconstruct_path(came_from, start_idx, goal_idx)
                sparse_path = self.make_sparse_path(self.path)
                self.save_path(sparse_path, self.path_filename)
                return

            for dx, dy in [(-1, 0), (1, 0), (0, -1), (0, 1),(1, 1), (-1, -1), (1, -1), (-1, 1)]:
                neighbor = (current[0] + dx, current[1] + dy)
                # print(f"Neighbor: {neighbor}")
                if self.is_valid(neighbor[0], neighbor[1]):
                    new_cost = cost_so_far[current] + ((abs(neighbor[0] - current[0]) **2) + (abs(neighbor[1] - current[1]) **2)) ** 0.5
                    if neighbor not in cost_so_far or new_cost < cost_so_far[neighbor]:
                        cost_so_far[neighbor] = new_cost
                        priority = new_cost
                        heapq.heappush(open_list, (priority, neighbor))
                        came_from[neighbor] = current

        return []

    def reconstruct_path(self, came_from, start, goal):
        """
        Reconstruct the path from start to goal in world coordinates.
        Args:
            came_from: Dictionary containing the parent of each node.
            start: Start node in grid indices.
            goal: Goal node in grid indices.
        Returns:
            path: List of (x, y) tuples in world coordinates.
        """
        current = goal
        path = []
        while current != start:
            path.append(current)  # Convert grid indices to world coordinates
            current = came_from[current]
        path.append(start)  # Add the start node in world coordinates
        return path[::-1]  # Reverse the path


    def _grid_to_world(self, grid_node):
        """
        Convert grid indices to world coordinates.
        Args:
            grid_node: (grid_x, grid_y) tuple in grid indices.
        Returns:
            (world_x, world_y): Corresponding world coordinates.
        """
        grid_x, grid_y = grid_node
        world_x = self.x_range[0] + grid_x *self.resolution
        world_y = self.y_range[0] + grid_y *self.resolution
        return (world_x, world_y)

    def make_sparse_path(self, path, num_points=20):
        """
        Make the path sparse for use with CubicSplineCourse.
        Args:
            path: Full path as a list of (x, y) tuples in world coordinates.
            num_points: Number of points to include in the sparse path.
        Returns:
            sparse_path: A sparse path with evenly spaced world coordinates.
        """
        if len(path) <= num_points:
            # The path is already short enough: keep every point, in world coordinates
            return [self._grid_to_world(node) for node in path]

        # Use linear spacing to select points
        indices = np.linspace(0, len(path) - 1, num_points, dtype=int)
        sparse_path = [self._grid_to_world(path[i]) for i in indices]
        return sparse_path

    def save_path(self, path, filename):

        """Save path to a json file."""
        if not Path(filename).exists():
            Path(filename).touch()
        path = [node for node in path]
        with open(filename, "w") as f:
            json.dump(path, f)


    def visualize_search(self, gif_name=None):
        if gif_name is None:
            return

        print(f"Exploring {len(self.explored_nodes)} nodes.")
        if not self.explored_nodes:
            print("Error: No explored nodes. Ensure search() is executed before visualize_search().")
            return

        # Reduce frames by sampling every nth node to prevent memory exhaustion
        max_frames = 2000  # Maximum number of animation frames
        frame_step = max(1, len(self.explored_nodes) // max_frames)
        sampled_nodes = self.explored_nodes[::frame_step]
        
        print(f"Reducing animation frames from {len(self.explored_nodes)} to {len(sampled_nodes)} nodes.")

        figure = plt.figure(figsize=(10, 8))
        axes = figure.add_subplot(111)
        axes.set_aspect("equal")
        axes.set_xlabel("X [m]", fontsize=15)
        axes.set_ylabel("Y [m]", fontsize=15)

        self.sampled_nodes = sampled_nodes  # Store for update_frame access

        self.anime = anm.FuncAnimation(
            figure,
            self.update_frame,
            fargs=(axes, self.path),
            frames=len(sampled_nodes) + len(self.path),  # Include frames for the path
            interval=50,
            repeat=False,
        )

        if is_save_gif_enabled():
            try:
                print("Saving animation...")
                try:
                    self.anime.save(gif_name, writer="pillow", fps=20,
                                    savefig_kwargs={'bbox_inches': 'tight', 'dpi': 100})
                except Exception:
                    self.anime.save(gif_name, writer="pillow")
                print("Animation saved successfully.")
            except Exception as e:
                print(f"Error saving animation: {e}")
                try:
                    mp4_name = gif_name.replace('.gif', '.mp4')
                    self.anime.save(mp4_name, writer="ffmpeg", fps=20)
                    print(f"Saved as MP4 instead: {mp4_name}")
                except Exception as e2:
                    print(f"Both GIF and MP4 saving failed: {e2}")
        else:
            plt.show()

        # clear existing plot and close existing figure
        plt.clf()
        plt.close()


    def update_frame(self, i, axes, path):
        """
        Update frame for visualization using cell filling, including path reconstruction.
        Args:
            i: Current frame index.
            axes: Matplotlib axes to draw on.
            path: The reconstructed path to draw after exploration.
        """
        # Create a copy of the original grid to avoid modifying the source
        display_grid = self.grid.copy()
        
        # Exploration phase
        if i < len(self.sampled_nodes):
            # Mark explored nodes up to current frame
            for j in range(i + 1):
                node = self.sampled_nodes[j]
                grid_x = int(node[0])
                grid_y = int(node[1])
                if 0 <= grid_x < display_grid.shape[1] and 0 <= grid_y < display_grid.shape[0]:
                    display_grid[grid_y, grid_x] = 0.25  # Set a value to represent explored nodes

        # Path reconstruction phase
        else:
            # Show all explored nodes
            for node in self.sampled_nodes:
                grid_x = int(node[0])
                grid_y = int(node[1])
                if 0 <= grid_x < display_grid.shape[1] and 0 <= grid_y < display_grid.shape[0]:
                    display_grid[grid_y, grid_x] = 0.25
                    
            # Show path up to current frame
            path_index = i - len(self.sampled_nodes)
            if path_index < len(path):
                for j in range(path_index + 1):
                    node = path[j]
                    grid_x = int(node[0])
                    grid_y = int(node[1])
                    if 0 <= grid_x < display_grid.shape[1] and 0 <= grid_y < display_grid.shape[0]:
                        display_grid[grid_y, grid_x] = 0.5  # Set a value to represent the path

        # Clear the axes and redraw the updated grid
        axes.clear()

        # Define RGB colors for each grid value
        # Colors in the format [R, G, B], where values are in the range [0, 1]
        colors = [
            [1.0, 1.0, 1.0],  # Free space (white)
            [0.4, 0.8, 1.0],  # Explored nodes (light blue)
            [0.0, 1.0, 0.0],  # Path (green)
            [0.5, 0.5, 0.5],  # Clearance space (yellow-orange)
            [0.0, 0.0, 0.0],  # Obstacles (red)
        ]

        # Create a colormap
        custom_cmap = ListedColormap(colors)

        axes.imshow(display_grid, extent=[self.x_range[0], self.x_range[-1], self.y_range[0], self.y_range[-1]],
                    origin='lower', cmap=custom_cmap, alpha=0.8)
        axes.plot(self.start[0], self.start[1], 'go', label="Start")
        axes.plot(self.goal[0], self.goal[1], 'ro', label="Goal")
        axes.legend()


if __name__ == "__main__":

    # The path to the map file where the planner will search for a path
    map_file = "map.json"
    # Define the path file to save the path that is generated by the planner
    path_file = "path.json"
    # Visualize the search process and save the gif
    gif_path = "dijkstra_search.gif"

    x_lim, y_lim = MinMax(-5, 55), MinMax(-20, 25)

    # Define the start and goal positions
    start = (0, 0)
    goal = (50, -10)

    # Create the Dijkstra planner
    planner = DijkstraPathPlanner(start, goal, map_file, x_lim=x_lim, y_lim=y_lim, path_filename=path_file, gif_name=gif_path)
