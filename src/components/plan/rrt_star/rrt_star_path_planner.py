"""
rrt_star_path_planner.py

Author: Erwin Lejeune

This module implements the RRT* (Rapidly-exploring Random Tree Star) algorithm for path planning.
RRT* is an improved version of RRT that includes path optimization through rewiring.
After adding a new node, RRT* connects it to the nearby node that gives the lowest cost, and
rewires the other nearby nodes through the new node when that makes them cheaper.
By default, the search doesn't stop at the first path to the goal. It keeps adding and rewiring
nodes until max_iterations, so the path gets shorter or stays the same as more samples are added.
"""

import numpy as np
import matplotlib.pyplot as plt
import matplotlib.animation as anm
import sys
from pathlib import Path
from matplotlib.collections import LineCollection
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

# The search animation shows the tree once every this number of iterations
ITERATIONS_PER_FRAME = 25
# The last frame is repeated this number of times, so the final path can be seen
NUM_LAST_FRAMES = 20


class RrtStarPathPlanner:
    def __init__(self, start, goal, map_file, x_lim=None, y_lim=None, path_filename=None, gif_name=None, max_iterations=5000, step_size=0.5, goal_sample_rate=0.05, rewire_radius=None,
                 stop_at_first_solution: bool = False):
        """
        Initialize the RRT* planner.
        Args:
            start: (x, y) tuple for start position in world coordinates.
            goal: (x, y) tuple for goal position in world coordinates.
            map_file: Path to the grid map file.
            x_lim: MinMax object for x-axis range of the grid.
            y_lim: MinMax object for y-axis range of the grid.
            path_filename: Path to save the generated path.
            gif_name: Path to save the animation as a GIF.
            max_iterations: Maximum number of iterations for RRT*.
            step_size: Maximum distance to extend the tree in each step.
            goal_sample_rate: Probability of sampling the goal position.
            rewire_radius: Radius for finding nearby nodes for rewiring. If None, uses step_size * 2.
            stop_at_first_solution: If False, all max_iterations iterations are run to keep shortening the path.
                If True, the search stops at the first path to the goal.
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
        self.rewire_radius = rewire_radius if rewire_radius is not None else step_size * 2.0
        self.stop_at_first_solution = stop_at_first_solution
        # (number of iterations done, path length [m], path) every time a shorter path to the goal is found
        self.path_history = []
        # (number of iterations done, tree edges, number of paths found) for each frame of the animation
        self.tree_history = []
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
        return nodes[nearest_idx], nearest_idx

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

    def get_nearby_nodes(self, nodes, point, radius):
        """
        Find all nodes within a given radius of a point.
        Args:
            nodes: List of nodes in the tree.
            point: The point to search around.
            radius: Search radius.
        Returns:
            List of (node, index) tuples for nodes within radius.
        """
        nearby = []
        for idx, node in enumerate(nodes):
            distance = np.linalg.norm(np.array(node) - np.array(point))
            if distance <= radius:
                nearby.append((node, idx))
        return nearby

    def get_cost(self, nodes, parent, node_idx):
        """
        Calculate the cost from start to a node.
        Args:
            nodes: List of all nodes.
            parent: Dictionary mapping node index to parent index.
            node_idx: Index of the node.
        Returns:
            Total cost from start to the node.
        """
        cost = 0.0
        current_idx = node_idx
        while current_idx is not None and current_idx != 0:
            parent_idx = parent.get(current_idx)
            if parent_idx is None:
                break
            cost += np.linalg.norm(np.array(nodes[current_idx]) - np.array(nodes[parent_idx]))
            current_idx = parent_idx
        return cost

    def search(self):
        """
        RRT* algorithm to find a path from start to goal and to shorten it.

        The goal is not a node of the tree during the search. Instead, goal_parents keeps every node
        (including the start) that can be connected to the goal, and the shortest path goes through
        the best one of them.
        """
        nodes = [self.start]  # Initialize tree with start node
        parent = {0: None}  # Parent relationship in the tree
        cost = {0: 0.0}  # Cost from start to each node
        # Indices of the nodes that can be connected to the goal. The start is one of them if it is close enough.
        goal_parents = [0] if self._can_connect_to_goal(self.start) else []
        num_iterations = self.max_iterations
        print(f"Start: {self.start}, Goal: {self.goal}")

        for iteration in range(self.max_iterations):
            if iteration % ITERATIONS_PER_FRAME == 0:
                self._record_tree(iteration)

            # Sample a random point or the goal with a certain probability
            if np.random.rand() < self.goal_sample_rate:
                random_point = self.goal
            else:
                random_point = (
                    np.random.uniform(self.x_min, self.x_max),
                    np.random.uniform(self.y_min, self.y_max)
                )

            # Find the nearest node in the tree to the random point
            nearest_node, nearest_idx = self.get_nearest_node(nodes, random_point)

            # Try to extend the tree from the nearest node towards the random point
            new_node = self.extend(nearest_node, random_point)
            if new_node is None:
                continue

            # Check if the line segment from nearest_node to new_node is collision-free
            if not self.line_collision_check(nearest_node, new_node):
                continue

            # Find nearby nodes for potential rewiring
            nearby_nodes = self.get_nearby_nodes(nodes, new_node, self.rewire_radius)
            
            # Choose the best parent (lowest cost)
            best_parent_idx = nearest_idx
            best_cost = cost[nearest_idx] + np.linalg.norm(np.array(new_node) - np.array(nearest_node))
            
            for nearby_node, nearby_idx in nearby_nodes:
                if nearby_idx == nearest_idx:
                    continue
                # Check if connecting through this node is collision-free
                if self.line_collision_check(nearby_node, new_node):
                    new_cost = cost[nearby_idx] + np.linalg.norm(np.array(new_node) - np.array(nearby_node))
                    if new_cost < best_cost:
                        best_cost = new_cost
                        best_parent_idx = nearby_idx

            # Add the new node to the tree
            node_idx = len(nodes)
            nodes.append(new_node)
            parent[node_idx] = best_parent_idx
            cost[node_idx] = best_cost
            self.explored_nodes.append(new_node)
            
            # Remove old edge if parent changed, add new edge
            if best_parent_idx != nearest_idx:
                # Remove old edge from visualization (if it exists)
                old_edge = (nodes[nearest_idx], new_node)
                if old_edge in self.tree_edges:
                    self.tree_edges.remove(old_edge)
            self.tree_edges.append((nodes[best_parent_idx], new_node))

            # Rewire: Check if nearby nodes can get a better path through new_node
            for nearby_node, nearby_idx in nearby_nodes:
                if nearby_idx == node_idx:
                    continue
                # Check if connecting through new_node gives better cost
                if self.line_collision_check(new_node, nearby_node):
                    new_cost = cost[node_idx] + np.linalg.norm(np.array(nearby_node) - np.array(new_node))
                    if new_cost < cost[nearby_idx]:
                        # Rewire: change parent of nearby_node to new_node
                        old_parent_idx = parent[nearby_idx]
                        if old_parent_idx is not None:
                            # Remove old edge
                            old_edge = (nodes[old_parent_idx], nearby_node)
                            if old_edge in self.tree_edges:
                                self.tree_edges.remove(old_edge)
                        # Update parent and cost
                        parent[nearby_idx] = node_idx
                        cost[nearby_idx] = new_cost
                        # Add new edge
                        self.tree_edges.append((new_node, nearby_node))
                        # Update costs of all descendants (propagate cost change)
                        self._update_descendant_costs(nodes, parent, cost, nearby_idx)

            if self._can_connect_to_goal(new_node):
                goal_parents.append(node_idx)

            if not goal_parents:
                continue

            # Rewiring can lower the cost of any node, so calculate the path lengths again from the current costs
            path_lengths = [cost[idx] + np.linalg.norm(np.array(self.goal) - np.array(nodes[idx])) for idx in goal_parents]
            shortest = np.argmin(path_lengths)
            if not self.path_history or path_lengths[shortest] < self.path_history[-1][1]:
                path = self._reconstruct_rrt_path(nodes, parent, goal_parents[shortest]) + [self.goal]
                self.path_history.append((iteration + 1, path_lengths[shortest], path))

            if self.stop_at_first_solution:
                num_iterations = iteration + 1
                break

        if self.path_history:
            first_num_iterations, first_length, _ = self.path_history[0]
            _, final_length, self.path = self.path_history[-1]
            print(f"First path after {first_num_iterations} iterations: {first_length:.2f} m")
            print(f"Shortest path after {num_iterations} iterations: {final_length:.2f} m")
            self.explored_nodes.append(self.goal)
            self.tree_edges.append((self.path[-2], self.goal))
            self._record_tree(num_iterations)
            sparse_path = self.make_sparse_path(self.path)
            self.save_path(sparse_path, self.path_filename)
            return

        self._record_tree(num_iterations)
        print(f"Goal not found within {self.max_iterations} iterations.")
        # If goal is not found, return the path to the closest node
        if len(nodes) > 1:
            distances = [np.linalg.norm(np.array(node) - np.array(self.goal)) for node in nodes]
            closest_idx = np.argmin(distances)
            self.path = self._reconstruct_rrt_path(nodes, parent, closest_idx)
            sparse_path = self.make_sparse_path(self.path)
            self.save_path(sparse_path, self.path_filename)

    def _can_connect_to_goal(self, node: tuple[float, float]) -> bool:
        """
        Check if a node is close enough to the goal and the segment between them is collision-free.
        A node on the goal itself is rejected, because the path would contain the goal twice.
        Args:
            node: (x, y) tuple of the node in world coordinates, in meters.
        Returns:
            True if the path can go from the node straight to the goal, False otherwise.
        """
        distance_to_goal = np.linalg.norm(np.array(node) - np.array(self.goal))
        if not 1e-6 < distance_to_goal < self.step_size * 2:
            return False
        return self.line_collision_check(node, self.goal)

    def _record_tree(self, iteration: int) -> None:
        """
        Record the current tree for the animation.
        The edges are copied, because rewiring replaces edges that were already drawn.
        Args:
            iteration: Number of iterations done so far.
        """
        self.tree_history.append((iteration, list(self.tree_edges), len(self.path_history)))

    def _update_descendant_costs(self, nodes, parent, cost, node_idx):
        """
        Update costs of all descendants after rewiring.
        Args:
            nodes: List of all nodes.
            parent: Dictionary mapping node index to parent index.
            cost: Dictionary mapping node index to cost.
            node_idx: Index of the node whose cost changed.
        """
        # Find all children of this node
        children = [idx for idx, p_idx in parent.items() if p_idx == node_idx]
        for child_idx in children:
            if child_idx in cost and child_idx in parent and parent[child_idx] is not None:
                parent_idx = parent[child_idx]
                cost[child_idx] = cost[parent_idx] + np.linalg.norm(np.array(nodes[child_idx]) - np.array(nodes[parent_idx]))
                # Recursively update children
                self._update_descendant_costs(nodes, parent, cost, child_idx)

    def _reconstruct_rrt_path(self, nodes, parent, goal_idx):
        """
        Reconstruct the path from start to goal in the RRT* tree.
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
            return path

        indices = np.linspace(0, len(path) - 1, num_points, dtype=int)
        sparse_path = [path[i] for i in indices]
        return sparse_path

    def save_path(self, path, filename):
        """Save path to a json file."""
        if filename is None:
            return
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
            fargs=(axes,),
            frames=len(self.tree_history) + NUM_LAST_FRAMES,
            interval=100,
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

        plt.clf()
        plt.close()

    def update_frame(self, i, axes):
        """
        Update frame for visualization showing the tree and the shortest path at one iteration.
        The first path stays visible, so it can be compared with the shortest one.
        Args:
            i: Current frame index.
            axes: Matplotlib axes to draw on.
        """
        axes.clear()
        iteration, tree_edges, num_paths = self.tree_history[min(i, len(self.tree_history) - 1)]

        colors = [
            [1.0, 1.0, 1.0],  # Free space (white)
            [0.0, 0.0, 0.0],  # Obstacles (black)
        ]
        custom_cmap = ListedColormap(colors)

        axes.imshow(self.grid, extent=[self.x_range[0], self.x_range[-1], self.y_range[0], self.y_range[-1]],
                    origin='lower', cmap=custom_cmap, alpha=0.8)

        # Draw the tree as it was at this iteration
        axes.add_collection(LineCollection(tree_edges, colors='b', linewidths=0.5, alpha=0.5))

        # Draw the first path and the shortest path found so far
        path_length_text = "no path yet"
        if num_paths > 0:
            _, first_length, first_path = self.path_history[0]
            _, shortest_length, shortest_path = self.path_history[num_paths - 1]
            path_length_text = f"Path length {shortest_length:.2f} m"
            axes.plot(*zip(*first_path), '--', color='darkorange', linewidth=2, label=f"First path ({first_length:.2f} m)")
            axes.plot(*zip(*shortest_path), 'g-', linewidth=2, label="Shortest path so far")

        # Draw start and goal
        axes.plot(self.start[0], self.start[1], 'go', markersize=10, label="Start")
        axes.plot(self.goal[0], self.goal[1], 'ro', markersize=10, label="Goal")

        axes.set_xlabel("X [m]", fontsize=15)
        axes.set_ylabel("Y [m]", fontsize=15)
        axes.set_title(f"RRT* Path Planning - Iteration {iteration}, {path_length_text}", fontsize=12)
        axes.legend(loc="upper left")
        axes.set_xlim(self.x_min, self.x_max)
        axes.set_ylim(self.y_min, self.y_max)
        axes.set_aspect("equal")


if __name__ == "__main__":

    map_file = "map.json"
    path_file = "path.json"
    gif_path = "rrt_star_search.gif"

    x_lim, y_lim = MinMax(-5, 55), MinMax(-20, 25)

    start = (0, 0)
    goal = (50, -10)

    planner = RrtStarPathPlanner(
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
