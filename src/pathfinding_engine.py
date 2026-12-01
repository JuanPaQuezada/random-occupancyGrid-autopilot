import heapq
from collections import deque
from math import inf

def bushfire_distance_bfs(cost_map):
    height, width=len(cost_map), len(cost_map[0])
    distance=[[inf]*width for _ in range(height)]
    queue=deque()

    #all walls are considered as starting points for the BFS
    for y in range(height):
        for x in range(width):
            if cost_map[y][x]==float('inf'):
                distance[y][x]=0
                queue.append((x,y))
    #BFS to calculate the distance from each cell to the nearest wall
    while queue:
        x,y=queue.popleft()
        for dx,dy in ((1,0),(0,1),(-1,0),(0,-1)):
            nx,ny=x+dx,y+dy 
            if 0<=nx < width and 0<=ny<height and cost_map[ny][nx]!=float('inf') and distance[ny][nx]==float('inf'):
                distance[ny][nx]=distance[y][x]+1
                queue.append((nx,ny))
    return distance
class Node:
    def __init__(self, x, y, g=float('inf'), h=0, parent=None):
        self.x = x
        self.y = y
        self.g = g
        self.h = h
        self.parent = parent
        
    @property
    def f(self):
        return self.g + self.h
    def __lt__(self, other):
        if self.f != other.f:
            return self.f < other.f
        return self.g > other.g

min_heap = []
heapq.heapify(min_heap)

def manhattan_distance(p1, p2):
    return abs(p1[0] - p2[0]) + abs(p1[1] - p2[1])

def has_clearance(cost_map, x, y, clearance):
    height = len(cost_map)
    width = len(cost_map[0])
    for dy in range(-clearance, clearance + 1):
        for dx in range(-clearance, clearance + 1):
            nx, ny = x + dx, y + dy
            if 0<=ny < height and 0<=nx < width:
                if cost_map[ny][nx] == float('inf'):
                    return False
    return True

def a_star(cost_map, start, goal):
    open_list = []
    wall_distance = bushfire_distance_bfs(cost_map)
    closed_list = {}
    start_h = manhattan_distance(start, goal)
    start_node = Node(start[0], start[1], g=0, h=start_h)
    heapq.heappush(open_list, start_node)
    closed_list[(start[0], start[1])] = 0
     
    while open_list:
        current = heapq.heappop(open_list)
        current_pos = (current.x, current.y)
        
        if current.g > closed_list.get(current_pos, float('inf')):
            continue
       #reducir la distancia de los caminos abiertos y cerrados para que no tope con la pared  
        if current_pos == goal:
            path=[]
            while current:
                path.append((current.x, current.y))
                current = current.parent
            return path[::-1]
        
        for dx, dy in [(1,0), (0,1), (-1,0), (0,-1)]:
            nx, ny = current.x + dx, current.y + dy
            nbr_pos = (nx, ny)
            if not (0 <= ny < len(cost_map) and 0 <= nx < len(cost_map[0])):
                continue
            clearance_one= has_clearance(cost_map, nx, ny, clearance=1)
            clearance_zero= has_clearance(cost_map, nx, ny, clearance=0)

            if not clearance_zero:
               continue
            step_cost = cost_map[ny][nx] 
            # Ignorar obstáculos
            if step_cost == float('inf'):
                continue
                
            distance=wall_distance[ny][nx]
            safety_penalty=0.5/max(distance,1)
            if not clearance_one:
                safety_penalty=max(safety_penalty,0.5)

            tentative_g=current.g+step_cost+safety_penalty
            nbr_pos=(nx, ny)
            if tentative_g < closed_list.get(nbr_pos, float('inf')):
                closed_list[nbr_pos] = tentative_g
                neighbor_h = manhattan_distance(nbr_pos, goal)
                neighbor_node = Node(nx, ny, g=tentative_g, h=neighbor_h, parent=current)
                heapq.heappush(open_list, neighbor_node)  
            
    return []

def visualize_path(cost_map, path, start, goal):
    if not path:
        print("No path found.")
    
    height = len(cost_map)
    width = len(cost_map[0])
    for y in range(height):
        row = ""
        for x in range(width):
            pos = (x,y)
            if pos == start:
                row += "S "
            elif pos == goal:
                row += "G "
            elif pos in path:
                row += "* "
            elif cost_map[y][x] == float('inf'):
                row += "# "
            else:
                row += ". "
        print(row)
