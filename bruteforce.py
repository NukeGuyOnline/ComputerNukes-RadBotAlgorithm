import re
import time

def read_map(filename):
    grid = []
    radiation_nodes = {}
    start_position = None

    with open(filename, "r") as file:
        for y, line in enumerate(file):
            # Find each cell by its brackets.
            # This also handles two-digit radiation tokens like [10].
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
        raise ValueError("Map does not contain a starting position [F].")

    if not grid or any(len(row) != len(grid[0]) for row in grid):
        raise ValueError("Map has inconsistent row widths.")

    return grid, start_position, radiation_nodes



def get_neighbors(position, grid):
    x, y = position

    possible_moves = [
        (x, y - 1),      # Up
        (x, y + 1),      # Down
        (x - 1, y),      # Left
        (x + 1, y),      # Right
        (x - 1, y - 1),  # Up-left
        (x + 1, y - 1),  # Up-right
        (x - 1, y + 1),  # Down-left
        (x + 1, y + 1)   # Down-right
    ]

    neighbors = []

    for new_x, new_y in possible_moves:
        # Check grid boundaries.
        if new_y < 0 or new_y >= len(grid):
            continue

        if new_x < 0 or new_x >= len(grid[0]):
            continue

        # The robot cannot enter obstacles.
        if grid[new_y][new_x] == "X":
            continue

        neighbors.append((new_x, new_y))

    return neighbors



def find_reachable_nodes(grid, start_position, radiation_nodes):
    # Find every radiation node connected to the starting position.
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

        for neighbor in get_neighbors(position, grid):
            if neighbor not in visited:
                stack.append(neighbor)

    return reachable_nodes


def brute_force_search(grid, start_position, radiation_nodes):
    # First identify which radiation nodes are reachable.
    reachable_nodes = find_reachable_nodes(
        grid, start_position, radiation_nodes
    )

    unreachable_nodes = set(radiation_nodes.keys()) - reachable_nodes

    # Assign each reachable radiation node a bit position.
    node_indices = {}

    for index, position in enumerate(reachable_nodes):
        node_indices[position] = index

    # A bit of 1 means that radiation node has been collected.
    all_collected = (1 << len(reachable_nodes)) - 1

    # Each state contains:
    # (robot position, collected radiation mask, movement path)
    start_state = (start_position, 0)

    stack = [(start_position, 0, [start_position])]
    visited_states = {start_state}

    while stack:
        position, collected_mask, path = stack.pop()

        # Check whether every reachable node has been collected.
        if collected_mask == all_collected:
            return path, reachable_nodes, unreachable_nodes

        # Explore every possible movement.
        neighbors = get_neighbors(position, grid)

        for neighbor in neighbors:
            new_mask = collected_mask

            # Collect the radiation node if one is present.
            if neighbor in node_indices:
                node_index = node_indices[neighbor]
                new_mask = new_mask | (1 << node_index)

            new_state = (neighbor, new_mask)

            # Do not explore the same meaningful state twice.
            if new_state not in visited_states:
                visited_states.add(new_state)

                new_path = path + [neighbor]

                stack.append((neighbor, new_mask, new_path))

    return None, reachable_nodes, unreachable_nodes


def calculate_distance(path):
    total_distance = 0

    for i in range(1, len(path)):
        previous = path[i - 1]
        current = path[i]

        x_difference = abs(current[0] - previous[0])
        y_difference = abs(current[1] - previous[1])

        if x_difference == 1 and y_difference == 1:
            total_distance += 1.4
        else:
            total_distance += 1

    return total_distance



def main():
    print("Starting brute force algorithm...")

    start_time = time.perf_counter()

    filename = input("What map would you like to read from?  ")
    grid, start_position, radiation_nodes = read_map(filename)

    print("Map successfully loaded!")
    print("Starting position:", start_position)
    print("Radiation nodes:", len(radiation_nodes))

    path, reachable_nodes, unreachable_nodes = brute_force_search(
        grid, start_position, radiation_nodes
    )

    end_time = time.perf_counter()

    if path is None:
        print("No complete collection route was found.")
        return

    # Calculate the total radiation value collected.
    total_exposure = 0

    for position in reachable_nodes:
        total_exposure += radiation_nodes[position]

    total_movements = len(path) - 1
    total_distance = calculate_distance(path)

    # Calculate collection percentage.
    if len(radiation_nodes) > 0:
        coverage = (len(reachable_nodes) / len(radiation_nodes)) * 100
    else:
        coverage = 100

    print("\n===== BRUTE FORCE RESULTS =====")

    print(f"Starting Position: {start_position}")
    print(f"Total Radiation Nodes: {len(radiation_nodes)}")
    print(f"Collected Nodes: {len(reachable_nodes)}")
    print(f"Unreachable Nodes: {len(unreachable_nodes)}")
    print(f"Collection Coverage: {coverage:.2f}%")

    print(f"\nTotal Radiation Exposure: {total_exposure}")
    print(f"Total Movements: {total_movements}")
    print(f"Total Distance Traveled: {total_distance:.2f} units")
    print(f"Execution Time: {end_time - start_time:.6f} seconds")   

    print("\nUnreachable Node Positions:")
    print(unreachable_nodes)

    print("\nCollection Route:")
    print(path)


if __name__ == "__main__":
    main()
