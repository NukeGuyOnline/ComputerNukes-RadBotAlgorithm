
import re
import time
import heapq


STRAIGHT_COST = 1.0
DIAGONAL_COST = 1.4


def read_map(filename):
    grid = []
    radiation_nodes = {}
    start_position = None

    with open(filename, "r") as file:
        for y, line in enumerate(file):

            # Find each cell by its brackets.
            cells = re.findall(r"\[([^\]]*)\]", line)

            row = []

            for x, cell in enumerate(cells):
                cell = cell.strip()
                row.append(cell)

                if cell == "F":
                    start_position = (x, y)

                elif cell.isdigit():
                    radiation_nodes[(x, y)] = int(cell)

            grid.append(row)

    if start_position is None:
        raise ValueError("Map does not contain [F].")

    if not grid or any(len(row) != len(grid[0]) for row in grid):
        raise ValueError("Map has inconsistent row widths.")

    return grid, start_position, radiation_nodes


def get_neighbors(position, grid):
    """
    Return neighboring coordinates and their movement costs.

    Coordinates use (x, y).
    """

    x, y = position

    possible_moves = [
        (x, y - 1, STRAIGHT_COST),       # Up
        (x, y + 1, STRAIGHT_COST),       # Down
        (x - 1, y, STRAIGHT_COST),       # Left
        (x + 1, y, STRAIGHT_COST),       # Right
        (x - 1, y - 1, DIAGONAL_COST),   # Up-left
        (x + 1, y - 1, DIAGONAL_COST),   # Up-right
        (x - 1, y + 1, DIAGONAL_COST),   # Down-left
        (x + 1, y + 1, DIAGONAL_COST)    # Down-right
    ]

    neighbors = []

    for new_x, new_y, movement_cost in possible_moves:

        # Check grid boundaries.
        if new_y < 0 or new_y >= len(grid):
            continue

        if new_x < 0 or new_x >= len(grid[0]):
            continue

        # The robot cannot enter walls.
        if grid[new_y][new_x] == "X":
            continue

        neighbors.append(((new_x, new_y), movement_cost))

    return neighbors


def diagonal_distance(a, b):
    """
    Octile distance heuristic.

    Straight movement costs 1.0.
    Diagonal movement costs 1.4.
    """

    dx = abs(a[0] - b[0])
    dy = abs(a[1] - b[1])

    diagonal_moves = min(dx, dy)
    straight_moves = max(dx, dy) - diagonal_moves

    return (
        diagonal_moves * DIAGONAL_COST
        + straight_moves * STRAIGHT_COST
    )


def find_reachable_nodes(grid, start_position, radiation_nodes):
    """
    Find radiation sources connected to the starting position.
    """

    visited = set()
    stack = [start_position]
    reachable_nodes = set()

    while stack:

        position = stack.pop()

        if position in visited:
            continue

        visited.add(position)

        if position in radiation_nodes:
            reachable_nodes.add(position)

        for neighbor, cost in get_neighbors(position, grid):

            if neighbor not in visited:
                stack.append(neighbor)

    return reachable_nodes


def reconstruct_path(parent, goal):
    """
    Reconstruct the travelled path in order
    """

    path = [goal]

    while path[-1] in parent:
        path.append(parent[path[-1]])

    path.reverse()

    return path


"""
A* searches for the nearest remaining radiation source.

f(n) = g(n) + h(n)

g(n) = Actual movement cost.
h(n) = Estimated octile distance to the nearest target.
"""
def a_star(grid, start_position, radiation_targets):

    if not radiation_targets:
        return None

    targets = set(radiation_targets)

    # All unexplored nodes
    open_list = []

    # Calculate the initial heuristic.
    initial_h = min(
        diagonal_distance(start_position, target)
        for target in targets
    )

    heapq.heappush(
        open_list,
        (initial_h, 0.0, start_position)
    )

    g_score = {start_position: 0.0}
    parent = {}
    closed = set() # All explored nodes

    while open_list:

        f_score, current_g, current = heapq.heappop(open_list)

        # Ignore outdated priority queue entries.
        if current_g > g_score.get(current, float("inf")):
            continue

        if current in closed:
            continue

        # Check whether a radiation source was reached.
        if current in targets:
            return reconstruct_path(parent, current)

        closed.add(current)

        # Explore all eight neighboring cells.
        for neighbor, movement_cost in get_neighbors(current, grid):

            if neighbor in closed:
                continue

            tentative_g = current_g + movement_cost

            if tentative_g < g_score.get(
                neighbor, float("inf")
            ):

                g_score[neighbor] = tentative_g
                parent[neighbor] = current

                # Estimate distance to the nearest remaining source.
                h_score = min(
                    diagonal_distance(neighbor, target)
                    for target in targets
                )

                # A* evaluation function.
                f_score = tentative_g + h_score

                heapq.heappush(
                    open_list,
                    (f_score, tentative_g, neighbor)
                )

    return None

"""
Calculate the total movement cost of the complete path.
"""
def calculate_distance(path):
    total_distance = 0.0

    for i in range(1, len(path)):

        previous = path[i - 1]
        current = path[i]

        x_difference = abs(current[0] - previous[0])
        y_difference = abs(current[1] - previous[1])

        if x_difference == 1 and y_difference == 1:
            total_distance += DIAGONAL_COST
        else:
            total_distance += STRAIGHT_COST

    return total_distance

"""
Repeatedly use A* to locate and remove radiation sources.
"""
def plan_cleanup(grid, start_position, radiation_nodes):
    # Identify all reachable radiation sources.
    reachable_nodes = find_reachable_nodes(
        grid,
        start_position,
        radiation_nodes
    )

    unreachable_nodes = (
        set(radiation_nodes.keys()) - reachable_nodes
    )

    # Keep track of radiation that has not been removed.
    remaining_nodes = {
        position: radiation_nodes[position]
        for position in reachable_nodes
    }

    # Stores cleaned radiation coordinates in visit order.
    CleanedRadiationList = []

    # Stores the complete robot path.
    CompletePath = [start_position]

    current_position = start_position

    print("\nAll radiation nodes:")

    for position, level in radiation_nodes.items():
        print(f"{position} -> Radiation level: {level}")

    # Continue until every reachable source is removed.
    while remaining_nodes:

        path = a_star(
            grid,
            current_position,
            remaining_nodes.keys()
        )

        # No remaining source can be reached.
        if path is None:
            break

        # Add the new path to the complete route.
        CompletePath.extend(path[1:])

        # The final position is the radiation source.
        radiation_position = path[-1]

        radiation_level = remaining_nodes.pop(radiation_position)

        # Record the cleaned source.
        CleanedRadiationList.append(radiation_position)

        # Update the robot's current position.
        current_position = radiation_position

        print(
            f"Removed radiation at {radiation_position} "
            f"| Level: {radiation_level}"
        )

    return (
        CompletePath,
        CleanedRadiationList,
        reachable_nodes,
        unreachable_nodes
    )


def main():
    # Ask the user which map to run.
    filename = input(
        "\nEnter map filename (map5.txt, map10.txt, "
        "map20.txt, map50.txt, or map2.txt): "
    ).strip()
    
    print("Starting A* radiation cleanup algorithm...")

    start_time = time.perf_counter() # starts time to track total computation time

    grid, start_position, radiation_nodes = read_map(filename)

    print("\nMap successfully loaded!")
    print("Selected Map:", filename)
    print("Starting position:", start_position)
    print("Radiation nodes:", len(radiation_nodes))

    
    path, CleanedRadiationList,reachable_nodes, unreachable_nodes = plan_cleanup(grid, start_position, radiation_nodes)

    end_time = time.perf_counter() # ends time to track total computation time

    total_exposure = sum(
        radiation_nodes[position]
        for position in CleanedRadiationList
    )

    total_movements = len(path) - 1
    total_distance = calculate_distance(path)

    if len(radiation_nodes) > 0:
        coverage = (
            len(CleanedRadiationList) / len(radiation_nodes)
        ) * 100
    else:
        coverage = 100

    print("\n===== A* RESULTS =====")

    print(f"Selected Map: {filename}")
    print(f"Starting Position: {start_position}")
    print(f"Total Radiation Nodes: {len(radiation_nodes)}")
    print(f"Collected Nodes: {len(CleanedRadiationList)}")
    print(f"Unreachable Nodes: {len(unreachable_nodes)}")
    print(f"Collection Coverage: {coverage:.2f}%")

    print(f"\nTotal Radiation Exposure: {total_exposure}")
    print(f"Total Movements: {total_movements}")
    print(f"Total Distance Traveled: {total_distance:.2f} units")
    print(f"Execution Time: {end_time - start_time:.3f} seconds")

    print("\nCleanedRadiationList:")
    print(CleanedRadiationList)

    print("\nUnreachable Node Positions:")
    print(unreachable_nodes)

    print("\nCollection Route:")
    print(path)

if __name__ == "__main__":
    main()