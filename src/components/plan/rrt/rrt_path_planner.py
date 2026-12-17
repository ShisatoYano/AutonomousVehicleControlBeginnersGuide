"""
rrt_path_planner.py

Author: Shantanu Parab

This module implements the RRT (Rapidly-exploring Random Tree) algorithm for path planning.
RRT is a sampling-based algorithm that efficiently finds collision-free paths in high-dimensional
configuration spaces by randomly sampling points and incrementally building a tree structure.
"""

import numpy as np
import matplotlib.pyplot as plt
import matplotlib.animation as anm
import sys
from pathlib import Path
from matplotlib.colors import ListedColormap

abs_dir_path = str(Path(__file__).absolute().parent)
relative_path = "/../../../components/"
relative_simulations = "/../../../simulations/"


sys.path.append(abs_dir_path + relative_path + "visualization")
sys.path.append(abs_dir_path + relative_path + "state")
sys.path.append(abs_dir_path + relative_path + "obstacle")
sys.path.append(abs_dir_path + relative_path + "plan/astar")
sys.path.append(abs_dir_path + relative_path + "mapping/grid")
sys.path.append(abs_dir_path + relative_path + "common")

from save_gif import is_save_gif_enabled
from state import State
from obstacle import Obstacle
from obstacle_list import ObstacleList
from binary_occupancy_grid import BinaryOccupancyGrid
from grid_line_cells import cells_on_segment
from min_max import MinMax
import json





class RrtPathPlanner:
    def __init__(self, start, goal, map_file, x_lim=None, y_lim=None, path_filename=None, gif_name=None, max_iterations=5000, step_size=0.5, goal_sample_rate=0.05):
        """
        Initialize the RRT planner, then run the search and visualize it.
        Args:
            start: (x, y) tuple for the start position in world coordinates [m].
            goal: (x, y) tuple for the goal position in world coordinates [m].
            map_file: Path to the occupancy grid (a 2D array, rows along y),
                saved as a .json, .npy or .png file. Any other extension
                raises ValueError. In the grid, 0 is a free cell and a
                non-zero value is an obstacle. A png image is binarized when
                it is loaded: pixels brighter than 0.5 (on a scale from 0 to
                1) become obstacles.
            x_lim: MinMax of the grid's x range in world coordinates [m]. The
                cell size is derived from it, so this is required even though
                it defaults to None: resolution = (x_max - x_min) / columns.
                Random points are sampled over this range.
            y_lim: MinMax of the grid's y range in world coordinates [m], also
                required. Cells are assumed square, so the same resolution is
                reused on y.
            path_filename: Path of the json file the sparse path (at most 20
                points) is written to after the search. When the goal is not
                reached, the path to the node closest to the goal is written
                instead. It is required even though it defaults to None:
                save_path() calls Path() on it, which raises TypeError on
                None.
            gif_name: Path of the gif file the search animation is saved to.
                When it is None there is no animation. With --save-gif on
                the command line the animation is saved to that path and not
                shown; without it the animation is shown with plt.show() and
                nothing is written (common/save_gif.py).
            max_iterations: Maximum number of iterations of the search [-].
                Each one draws one sample. The search stops earlier, as soon
                as a path to the goal is found.
            step_size: Maximum distance from the nearest node to a new node
                [m]. The search also tries to connect a new node to the goal
                when it is closer to the goal than 2 * step_size, so the last
                segment of the path can be longer than step_size.
            goal_sample_rate: Probability of sampling the goal position
                instead of a random point in each iteration [-], from 0 to 1.
        """
        self.start = start
        self.goal = goal
        self.explored_nodes = []
        self.tree_edges = []  # Store edges for visualization
        self.grid = self.load_grid_from_file(map_file)
        x_min, x_max = x_lim.min_value(), x_lim.max_value()
        y_min, y_max = y_lim.min_value(), y_lim.max_value()
        self.resolution = (x_max - x_min) / self.grid.shape[1]  # Width of each cell
        self.x_range = np.arange(x_min, x_max, self.resolution)
        self.y_range = np.arange(y_min, y_max, self.resolution)
        self.x_min, self.x_max = x_min, x_max
        self.y_min, self.y_max = y_min, y_max
        self.path = []
        self.path_filename = path_filename
        self.max_iterations = max_iterations
        self.step_size = step_size
        self.goal_sample_rate = goal_sample_rate
        self.start_idx = self._world_to_grid(self.start)
        self.goal_idx = self._world_to_grid(self.goal)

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

    def _world_to_grid(self, world_point):
        """
        Convert world coordinates to grid indices.
        Args:
            world_point: (x, y) tuple in world coordinates.
        Returns:
            (grid_x, grid_y): Corresponding grid indices.
        """
        grid_x = int((world_point[0] - self.x_range[0]) / self.resolution)
        grid_y = int((world_point[1] - self.y_range[0]) / self.resolution)
        return (grid_x, grid_y)

    def is_valid(self, x, y):
        """
        Check if a grid cell is within bounds and not an obstacle.
        x is the column index and y the row index of the grid, so the grid is read as self.grid[y, x].
        """
        # Check if indices are within bounds and not an obstacle
        return (0 <= x < self.grid.shape[1] and
                0 <= y < self.grid.shape[0] and
                self.grid[y, x] == 0)

    def line_collision_check(self, point1: tuple[float, float],
                             point2: tuple[float, float]) -> bool:
        """
        Check if the line segment between two points collides with obstacles.

        It checks every grid cell the segment passes through, so a segment
        cutting only a corner of an occupied cell is rejected.

        Args:
            point1: Segment start as an (x, y) tuple in world coordinates, in meters.
            point2: Segment end as an (x, y) tuple in world coordinates, in meters.

        Returns:
            True if the segment is collision-free, False otherwise.
        """
        cells = cells_on_segment(
            point1, point2, self.x_range[0], self.y_range[0], self.resolution
        )
        return all(self.is_valid(x, y) for x, y in cells)

    def get_nearest_node(self, nodes, random_point):
        """
        Find the nearest node in the tree to a random point.
        Args:
            nodes: List of nodes in the tree.
            random_point: The random point to find the nearest node to.
        Returns:
            The nearest node in the tree.
        """
        distances = [np.linalg.norm(np.array(node) - np.array(random_point)) for node in nodes]
        nearest_idx = np.argmin(distances)
        return nodes[nearest_idx]

    def extend(self, nearest_node, random_point):
        """
        Extend the tree from the nearest node towards the random point.
        Args:
            nearest_node: The nearest node in the tree.
            random_point: The random point to extend towards.
        Returns:
            A new node if extension is possible, None otherwise.
        """
        direction = np.array(random_point) - np.array(nearest_node)
        distance = np.linalg.norm(direction)
        if distance < 1e-6:  # Avoid division by zero
            return None
        direction = direction / distance
        new_point = np.array(nearest_node) + direction * min(self.step_size, distance)
        new_point = tuple(new_point)
        return new_point

    def search(self):
        """
        RRT algorithm to find a path from start to goal.
        """
        nodes = [self.start]  # Initialize tree with start node
        parent = {0: None}  # Parent relationship in the tree (maps node index to parent index)
        print(f"Start: {self.start}, Goal: {self.goal}")

        for iteration in range(self.max_iterations):
            # Sample a random point or the goal with a certain probability
            if np.random.rand() < self.goal_sample_rate:
                random_point = self.goal
            else:
                random_point = (
                    np.random.uniform(self.x_min, self.x_max),
                    np.random.uniform(self.y_min, self.y_max)
                )

            # Find the nearest node in the tree to the random point
            nearest_node = self.get_nearest_node(nodes, random_point)
            nearest_node_idx = nodes.index(nearest_node)

            # Try to extend the tree from the nearest node towards the random point
            new_node = self.extend(nearest_node, random_point)
            if new_node is None:
                continue

            # Check if the line segment from nearest_node to new_node is collision-free
            if not self.line_collision_check(nearest_node, new_node):
                continue

            # Add the new node to the tree
            node_idx = len(nodes)
            nodes.append(new_node)
            parent[node_idx] = nearest_node_idx  # Store the parent index, not the node tuple
            self.explored_nodes.append(new_node)
            self.tree_edges.append((nearest_node, new_node))

            # Check if the new node is close enough to the goal
            distance_to_goal = np.linalg.norm(np.array(new_node) - np.array(self.goal))
            if distance_to_goal < self.step_size * 2:
                # Try to connect to the goal
                if self.line_collision_check(new_node, self.goal):
                    print(f"Goal reached at iteration {iteration}")
                    # Reconstruct path
                    goal_node_idx = len(nodes)
                    parent[goal_node_idx] = node_idx
                    nodes.append(self.goal)
                    self.path = self._reconstruct_rrt_path(nodes, parent, goal_node_idx)
                    self.explored_nodes.append(self.goal)
                    sparse_path = self.make_sparse_path(self.path)
                    self.save_path(sparse_path, self.path_filename)
                    return

        print(f"Goal not found within {self.max_iterations} iterations.")
        # If goal is not found, return the path to the closest node
        if len(nodes) > 1:
            distances = [np.linalg.norm(np.array(node) - np.array(self.goal)) for node in nodes]
            closest_idx = np.argmin(distances)
            self.path = self._reconstruct_rrt_path(nodes, parent, closest_idx)
            sparse_path = self.make_sparse_path(self.path)
            self.save_path(sparse_path, self.path_filename)

    def _reconstruct_rrt_path(self, nodes, parent, goal_idx):
        """
        Reconstruct the path from start to goal in the RRT tree.
        Args:
            nodes: List of nodes in the tree.
            parent: Dictionary of parent relationships.
            goal_idx: Index of the goal node in the tree.
        Returns:
            path: List of (x, y) tuples representing the path.
        """
        path = []
        current_idx = goal_idx
        while current_idx is not None:
            path.append(nodes[current_idx])
            current_idx = parent.get(current_idx)
        return path[::-1]  # Reverse to get path from start to goal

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
            # If the path already has fewer points than num_points, return as-is
            return path

        # Use linear spacing to select points
        indices = np.linspace(0, len(path) - 1, num_points, dtype=int)
        sparse_path = [path[i] for i in indices]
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


        figure = plt.figure(figsize=(10, 8))
        axes = figure.add_subplot(111)
        axes.set_aspect("equal")
        axes.set_xlabel("X [m]", fontsize=15)
        axes.set_ylabel("Y [m]", fontsize=15)


        self.anime = anm.FuncAnimation(
            figure,
            self.update_frame,
            fargs=(axes, self.path),
            frames=len(self.explored_nodes) + len(self.path),  # Include frames for the path
            interval=50,
            repeat=False,
        )

        if is_save_gif_enabled():
            try:
                print("Saving animation...")
                self.anime.save(gif_name, writer="pillow")
                print("Animation saved successfully.")
            except Exception as e:
                print(f"Error saving animation: {e}")
        else:
            plt.show()

        # clear existing plot and close existing figure
        plt.clf()
        plt.close()


    def update_frame(self, i, axes, path):
        """
        Update frame for visualization showing RRT tree growth and path.
        Args:
            i: Current frame index.
            axes: Matplotlib axes to draw on.
            path: The reconstructed path to draw after exploration.
        """
        axes.clear()

        # Draw the grid
        colors = [
            [1.0, 1.0, 1.0],  # Free space (white)
            [0.0, 0.0, 0.0],  # Obstacles (black)
        ]
        custom_cmap = ListedColormap(colors)

        axes.imshow(self.grid, extent=[self.x_range[0], self.x_range[-1], self.y_range[0], self.y_range[-1]],
                    origin='lower', cmap=custom_cmap, alpha=0.8)

        # Draw tree edges up to the current frame
        num_edges = int((i / (len(self.tree_edges) + len(self.path))) * len(self.tree_edges))
        for j in range(min(num_edges, len(self.tree_edges))):
            edge = self.tree_edges[j]
            axes.plot([edge[0][0], edge[1][0]], [edge[0][1], edge[1][1]], 'b-', linewidth=0.5, alpha=0.5)

        # Draw explored nodes
        if self.explored_nodes:
            explored_x = [node[0] for node in self.explored_nodes[:min(i, len(self.explored_nodes))]]
            explored_y = [node[1] for node in self.explored_nodes[:min(i, len(self.explored_nodes))]]
            axes.scatter(explored_x, explored_y, c='lightblue', s=5, alpha=0.6)

        # Draw path
        path_start_frame = len(self.explored_nodes)
        if i >= path_start_frame and len(path) > 0:
            path_index = min(i - path_start_frame, len(path) - 1)
            path_segment = path[:path_index + 1]
            if len(path_segment) > 1:
                path_x = [node[0] for node in path_segment]
                path_y = [node[1] for node in path_segment]
                axes.plot(path_x, path_y, 'g-', linewidth=2, label="Path")

        # Draw start and goal
        axes.plot(self.start[0], self.start[1], 'go', markersize=10, label="Start")
        axes.plot(self.goal[0], self.goal[1], 'ro', markersize=10, label="Goal")

        axes.set_xlabel("X [m]", fontsize=15)
        axes.set_ylabel("Y [m]", fontsize=15)
        axes.set_title(f"RRT Path Planning - Iteration {i}", fontsize=12)
        axes.legend()
        axes.set_aspect("equal")


if __name__ == "__main__":

    # The path to the map file where the planner will search for a path
    map_file = "map.json"
    # Define the path file to save the path that is generated by the planner
    path_file = "path.json"
    # Visualize the search process and save the gif
    gif_path = "rrt_search.gif"

    x_lim, y_lim = MinMax(-5, 55), MinMax(-20, 25)

    # Define the start and goal positions
    start = (0, 0)
    goal = (50, -10)

    # Create the RRT planner
    planner = RrtPathPlanner(
        start, 
        goal, 
        map_file, 
        x_lim=x_lim, 
        y_lim=y_lim, 
        path_filename=path_file, 
        gif_name=gif_path,
        max_iterations=5000,
        step_size=0.5,
        goal_sample_rate=0.05
    )
    
