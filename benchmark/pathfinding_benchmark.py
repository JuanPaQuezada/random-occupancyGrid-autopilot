from src.d_star_lite import DStarLite
from src.pathfinding_engine import a_star
from src.mazeMapping import Map

# adapter functions keep the test scenarios independent of planner APIs.
def d_star_lite(grid, start, goal):
    planner = DStarLite(start=start, goal=goal, grid=grid)
    return planner.get_path()

algorithms={
        "A*": a_star,
        "D* Lite": d_star_lite
}



class PathfindingBenchmark:
    def __init__(self, seed, start, goal, width, height, density_rate, hardness_rate):
        self.seed = seed
        self.start = start
        self.goal = goal
        self.map=Map(width,height,density_rate,hardness_rate,start,goal,seed)
        self.grid=self.map.generate_map()
    def run_algorithm(self, algorithm_name):
        if algorithm_name not in algorithms:
            raise ValueError(f"Algorithm {algorithm_name} is not supported.")
        algorithm=algorithms.get(algorithm_name)
        return algorithm(self.grid, self.start, self.goal)
    def validate_path(self, path):
        if not path:
            return False
        if path[0]!=self.start or path[-1]!=self.goal:
            return False
        for x,y in path:
            if not (0<=x<self.map.width and 0<=y<self.map.height):
                return False

            if self.grid[y][x]==float('inf'):
                return False
               
         
        for (x1,y1),(x2,y2) in zip(path,path[1:]):
            if abs(x1-x2)+abs(y1-y2)!=1:
                return False
        return True
 
    def run_all(self):
        results={}
        for algorithm in algorithms.keys():
            results[algorithm]=self.run_algorithm(algorithm)
            valid=self.validate_path( results[algorithm])
            results[algorithm+"_valid"]=valid
        return results

test1=PathfindingBenchmark(seed=42, start=(0, 0), goal=(19, 19), width=20, height=20, density_rate=0.2, hardness_rate=0.1)
results=test1.run_all()
print("Results:", results)
