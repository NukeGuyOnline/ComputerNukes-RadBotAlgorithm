import random
import math
import re
import time
import multiprocessing #For cutting off the algorithm if it exceeds 6o seconds


def read_map(filename="map5.txt"):
    grid = []
    radiation_nodes = {}
    blocked_nodes = {}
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

                elif cell == "X":
                    blocked_nodes[(x, y)] = "X"

                elif cell.isdigit():
                    radiation_nodes[(x, y)] = int(cell)

            grid.append(row)

    if start_position is None:
        raise ValueError("Map does not contain a starting position [F].")

    if not grid or any(len(row) != len(grid[0]) for row in grid):
        raise ValueError("Map has inconsistent row widths.")

    return grid, start_position, radiation_nodes, blocked_nodes


'''
*****************
GLOBAL VARIABLES
*****************
'''
GRID, START, RADIATION, BLOCKED = read_map()

MOVES = [
    (-1, 0, 1.0),
    (1, 0, 1.0),
    (0, -1, 1.0),
    (0, 1, 1.0),
    (-1, -1, 1.4),
    (-1, 1, 1.4),
    (1, -1, 1.4),
    (1, 1, 1.4)
]

ROWS = len(GRID)
COLS = len(GRID[0])

POPULATION_SIZE = 300
GENERATIONS = 100
MUTATION_RATE = 0.15
ELITE_COUNT = 2
UNREACHABLE = 0
MAX_PATH_LENGTH = ROWS * COLS * 2
TARGET_PENALTY = 1000


#Makes sure the moves generates are valid for the given map
def get_valid_moves(current):
    valid_moves = []

    for i,(dx, dy, cost) in enumerate(MOVES):
        x = current[0] + dx
        y = current[1] + dy

        if x < 0 or x >= COLS:
            continue

        if y < 0 or y >= ROWS:
            continue

        next_pos = (x, y)

        if next_pos in BLOCKED:
            continue

        if dx != 0 and dy != 0:
            adjacent1 = (current[0] + dx, current[1])
            adjacent2 = (current[0], current[1] + dy)

            if adjacent1 in BLOCKED or adjacent2 in BLOCKED:
                continue

        valid_moves.append(i)

    return valid_moves


#Generates a random route of traversal and searching
def generate_route(individual):
    current = START
    visited_radiation = {}
    total_exposure = 0
    visited_positions = {START}
    path = [current]
    total_cost = 0
    valid = True

    for move in individual:
        dx, dy, cost = MOVES[move]

        next_pos = (current[0] + dx, current[1] +dy)
        x, y = next_pos

        if x < 0 or x >= COLS:
            valid = False
            break

        if y < 0 or y >= ROWS:
            valid = False
            break

        if next_pos in BLOCKED:
            valid = False
            break

        if dx != 0 and dy != 0: #Indicating diagonal
            adjacent1 = (current[0] + dx, current[1])
            adjacent2 = (current[0], current[1] + dy)

            if adjacent1 in BLOCKED or adjacent2 in BLOCKED:
                valid = False
                break

        current = next_pos
        path.append(current)
        total_cost += cost

        if next_pos in visited_positions:
            total_cost += 5
        visited_positions.add(next_pos)

        #Takes the value of the radiation into account
        if next_pos in RADIATION:
            if next_pos not in visited_radiation:
                radiation_value = RADIATION[next_pos]

                visited_radiation[next_pos] = radiation_value
                total_exposure += radiation_value

            if set(visited_radiation.keys()) == set(RADIATION.keys()):
                break

    return { #Dictionary of values to use throughout the program(especially for end results
        "path": path,
        "cost": total_cost,
        "visited": visited_radiation,
        "total_exposure": total_exposure,
        "valid": valid
    }


#Calculates fitness for a given path and assigns penalty points where needed
def fitness(individual):
    result = generate_route(individual)

    if not result["valid"]:
        return float("inf")

    missing_targets = set(RADIATION.keys()) - set(result["visited"].keys())

    penalty = len(missing_targets) * TARGET_PENALTY

    if missing_targets:
        path = result["path"]

        distance_penalty = sum(
            min(math.dist(position, target) for position in path)
            for target in missing_targets
        )

        penalty += distance_penalty * 25

    return result["cost"] + penalty


#Creates a path of random moves taken from the list of valid moves from get_valid_moves()
def create_individual():
    individual = []
    current = START
    visited = {START}

    route_length = random.randint(
        ROWS * COLS // 2,
        MAX_PATH_LENGTH
    )

    for _ in range(route_length):
        valid_moves = get_valid_moves(current)

        if not valid_moves:
            break

        # Prefer unvisited positions but occasionally allow revisits.
        unvisited_moves = [
            move for move in valid_moves
            if (
                   current[0] + MOVES[move][0],
                   current[1] + MOVES[move][1]
               ) not in visited
        ]

        if unvisited_moves and random.random() < 0.9:
            valid_moves = unvisited_moves

        move = random.choice(valid_moves)
        individual.append(move)

        dx, dy, _ = MOVES[move]
        current = (current[0] + dx, current[1] + dy)
        visited.add(current)

    return individual


#Creates an amount of individuals equal to the set population size
def create_population():
    return [
        create_individual()
        for _ in range(POPULATION_SIZE)
    ]


#Finds the best of a given population
def selection(population):
    tournament = random.sample(population, 2)
    return min(tournament, key=fitness)


#Randomly swaps pieces of two given paths to generate a new child path
def crossover(p1, p2):
    if random.random() < 0.35:
        return create_individual()

    route1 = generate_route(p1)
    route2 = generate_route(p2)

    if not route1["valid"] or not route2["valid"]:
        return create_individual()

    path1 = route1["path"]
    path2 = route2["path"]

    common_positions = list(set(path1) & set(path2))
    common_positions.remove(START) if START in common_positions else None

    if not common_positions:
        return create_individual()

    crossover_position = random.choice(common_positions)

    index1 = path1.index(crossover_position)
    index2 = path2.index(crossover_position)

    child = p1[:index1] + p2[index2:]

    if not generate_route(child)["valid"]:
        return create_individual()

    return child


#Mutates an individual based on its generation
def mutate(individual, generation):
    individual = individual[:]

    # Higher mutation early, lower mutation later.
    mutation_rate = 0.30 - (
            0.10 * generation / GENERATIONS
    )

    if random.random() >= mutation_rate:
        return individual

    if len(individual) < 2:
        return create_individual()

    mutation_point = random.randrange(len(individual))

    current = START
    visited = {START}

    for move in individual[:mutation_point]:
        dx, dy, _ = MOVES[move]
        current = (current[0] + dx, current[1] + dy)
        visited.add(current)

    new_individual = individual[:mutation_point]

    for _ in range(MAX_PATH_LENGTH - mutation_point):
        valid_moves = get_valid_moves(current)

        valid_moves = [
            move for move in valid_moves
            if (
                   current[0] + MOVES[move][0],
                   current[1] + MOVES[move][1]
               ) not in visited
        ]

        if not valid_moves:
            break

        move = random.choice(valid_moves)
        new_individual.append(move)

        dx, dy, _ = MOVES[move]
        current = (current[0] + dx, current[1] + dy)
        visited.add(current)

    return new_individual


#Primary genetic algorithm
def genetic_algorithm():
    population = create_population()
    best_solution = None

    complete_routes = 0

    for individual in population:
        result = generate_route(individual)

        if result["valid"] and set(result["visited"].keys()) == set(RADIATION.keys()):
            complete_routes += 1

    print(f"Complete routes in initial population: {complete_routes}")

    for gen in range(GENERATIONS):
        population.sort(key=fitness)
        current_best = population[0]

        if best_solution is None or fitness(current_best) < fitness(best_solution):
            best_solution = current_best[:]

        result = generate_route(best_solution)

        if result["valid"] and result["visited"] == set(RADIATION.keys()):
            if gen == 0:
                print("All targets reached in initial generation!")
            else:
                print(f"All targets reached in generation {gen}!")
            break

        new_population = population[:ELITE_COUNT]

        while len(new_population) < POPULATION_SIZE:
            if random.random() < 0.10:
                child = create_individual()
            else:
                parent1 = selection(population)
                parent2 = selection(population)

                child = crossover(parent1, parent2)
                child = mutate(child, gen)

            if not generate_route(child)["valid"]:
                child = create_individual()

            new_population.append(child)

        population = new_population

        #Testing purposes only
        '''
        if gen % 10 == 0:
            print(f"Generation {gen}:\nFitness: {fitness(best_solution):.2f}")
        '''

    return best_solution


#Runs the main portion of the algorithm so main() can deal with timing
def run_algorithm(queue):
    best_route = genetic_algorithm()
    result = generate_route(best_route)

    queue.put((best_route, result))


#Main execution of code, where timing and results are contained
def main():
    print("\nStarting genetic algorithm...")

    start_time = time.perf_counter()

    queue = multiprocessing.Queue()

    process = multiprocessing.Process(
        target=run_algorithm,
        args=(queue,)
    )

    process.start()

    #Wait a maximum of 60 seconds
    process.join(timeout=60)

    if process.is_alive():
        print("\nGenetic algorithm exceeded 60 seconds!")
        print("Terminating process.")

        process.terminate()
        process.join()

        return

    if process.exitcode != 0 or queue.empty():
        print("\nGenetic algorithm failed!")
        return

    best_route, result = queue.get()

    end_time = time.perf_counter()

    coverage = (len(result["visited"]) / len(RADIATION)) * 100

    total_exposure = result["total_exposure"]

    total_movements = len(result["path"]) - 1
    total_cost = result["cost"]

    route = result["path"]

    '''
    ********
    RESULTS
    ********
    '''
    print("Map successfully loaded!")
    print(f"Starting Position: {START}")
    print(f"Radiation Nodes: {len(RADIATION)}")

    print("\n===== GENETIC RESULTS =====")
    print(f"Starting Position: {START}")
    print(f"Total Radiation Nodes: {len(RADIATION)}")
    print(f"Unreachable Nodes: {UNREACHABLE}")
    print(f"Collection Coverage: {coverage:.2f}%")

    print(f"\nTotal Radiation Exposure: {total_exposure}")
    print(f"Total Movements: {total_movements}")
    print(f"Total Distance Traveled: {total_cost:.2f} units")
    print(f"Execution Time: {end_time - start_time:.6f} seconds")

    print(f"\nCollection Route:\n{route}")


if __name__ == "__main__":
    main()