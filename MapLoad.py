import random
import time
import sys


class Grid:
    def __init__ (self, bx,by):
        self.x_axis_boundry = bx
        self.y_axis_boundry = by

    def get_boundry(self):
        return [self.x_axis_boundry,self.y_axis_boundry]

class Position:
    def __init__(self,x, y, grid):
        self.x_pos = x
        self.y_pos = y
        self.grid = grid

    def set_position(self,x,y):
        self.x_pos = x
        self.y_pos = y

    def set_position_rand(self, pm_set):
        bound_x, bound_y = self.grid.get_boundry()
        x = random.randint(0, bound_x - 1)
        y = random.randint(0, bound_y - 1)
        
        # Tuple lookup in a set is O(1)
        while (x, y) in pm_set:
            x = (x + 3) % max(1, bound_x)
            y = abs(y - 3) % max(1, bound_y)
            
        self.set_position(x, y)
        return (x, y)
    
    def get_position(self):
        return (self.x_pos, self.y_pos)


class Robot:
    def __init__(self, grid):
       self.position = Position(0,0,grid)
           
    def move(self, pos):
        self.position.set_position(pos[0],pos[1])

class Radiation_node:
    def __init__(self, grid):
        self.position = Position(0,0, grid)
        self.radtoken = None

    def set_radtoken(self, token):
        self.radtoken = token

    def get_radToken(self):
        return self.radtoken

class Obsticle_node:
    def __init__(self, grid):
        self.position = Position(0,0, grid)
        

def mapset(grid):
    radFactor = 10 #this will determine a radioactive node for this amount of square units so, square unites per rad node
    obstRadRatio = 2 #how many obsticals per radioactive node
    i = 0
    bound = grid.get_boundry() 
    position_matrix = {(0, 0)}
    radAmount = int(bound[0]*bound[1]/radFactor)
    obstAmount = radAmount*obstRadRatio
    radMatrix =[]
    obstMatrix = []

    print("\nCreating Radiation Objects....")
    for i in range(radAmount):
        print(f"\rCurrent Progress: {(i/radAmount)*100:.1f}%", end="", flush=True)
                
        r = Radiation_node(grid)
        r.set_radtoken(random.randint(1, 10))
        pos = r.position.set_position_rand(position_matrix)
        position_matrix.add(pos)
        radMatrix.append(r)

    print("\nCreating Obstacle Objects....")
    for i in range(obstAmount):
        print(f"\rCurrent Progress: {(i/obstAmount)*100:.1f}%", end="", flush=True)        

        o = Obsticle_node(grid)
        pos = o.position.set_position_rand(position_matrix)
        position_matrix.add(pos)
        obstMatrix.append(o)

    return [radMatrix, obstMatrix, radAmount, obstAmount]



def main():
    start_time = time.perf_counter()
    bound_x = 100
    bound_y = 100
    g = Grid(bound_x,bound_y)
    radMatrix, obstMatrix, radAmount, obstAmount = mapset(g)

    print(f"\nYou are creating a {bound_x} by {bound_y} grid with {radAmount} radioactive nodes and {obstAmount} Obstacles")
    print("\nPre-computing Map Matrix....")

    # Pre-map all object positions into a dictionary for O(1) lookup
    grid_map = {(0, 0): " [F] "}
    for r in radMatrix:
        grid_map[r.position.get_position()] = f" [{r.get_radToken()}] "
    for o in obstMatrix:
        grid_map[o.position.get_position()] = " [X] "

    print("Writing to file....")
    with open("map100.txt", "w") as file:
        for j in range(bound_y):
            row_output = []
            for i in range(bound_x):
                # O(1) dictionary lookup for each coordinate
                cell = grid_map.get((i, j), " [ ] ")
                row_output.append(cell)
            
            # Write row by row instead of character by character
            file.write("".join(row_output) + "\n")

    end_time = time.perf_counter()
    print(f"\nTook {end_time - start_time:.4f} seconds to run.")


if __name__ == "__main__":
    main()