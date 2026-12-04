import heapq
class DStarLite:
    def __init__(self, start, goal, grid):
        self.grid=grid
        self.start=start
        self.goal=goal
        self.height=len(grid)
        self.width=len(grid[0])
        self.g=[[float('inf') for _ in range(self.width)] for _ in range(self.height)]
        self.rhs=[[float('inf') for _ in range(self.width)] for _ in range(self.height)]
        self.rhs[goal[1]][goal[0]]=0.0
        self.U=[] #priority queue
        self.km=0.0
        heapq.heappush(self.U,(self.calculate_key(goal), goal))
        self.compute_shortest_path()
    def heuristic(self, a, b):
        return abs(a[0]-b[0])+abs(a[1]-b[1])
    def calculate_key(self, s):
        x,y=s
        k1=min(self.g[y][x], self.rhs[y][x]) + self.heuristic(self.start, s)+self.km
        k2=min(self.g[y][x], self.rhs[y][x])
        return (k1, k2)
    def get_neighbors(self, s):
        x,y=s
        neighbors=[]
        for dx,dy in ((1,0),(0,1),(-1,0),(0,-1)):
            nx,ny=x+dx,y+dy
            if 0<=nx<self.width and 0<=ny<self.height:
                neighbors.append((nx,ny))
        return neighbors
    def cost(self, u, v):
        x,y=v
        x1,y1=u
        if self.grid[y][x]==float('inf') or self.grid[y1][x1]==float('inf'):
            return float('inf')
        else:
            return 1.0
    def update_vertex(self, u):
        x,y=u
        if u!=self.goal:
            self.rhs[y][x]=min(self.cost(u, s_prime)+self.g[s_prime[1]][s_prime[0]] for s_prime in self.get_neighbors(u))
        self.U=[(k, node) for (k, node) in self.U if node!=u]
        heapq.heapify(self.U)
        if self.g[y][x]!=self.rhs[y][x]:
            heapq.heappush(self.U, (self.calculate_key(u), u))
    def compute_shortest_path(self):
        sx, sy=self.start
        max_iterations=self.width*self.height*10
        iterations=0
        while self.U!=[] and (self.U[0][0]<self.calculate_key(self.start) or self.rhs[sy][sx]!=self.g[sy][sx]):
            iterations+=1
            if iterations>max_iterations:
                break
            k_old, u=heapq.heappop(self.U)
            k_new=self.calculate_key(u)
            ux, uy=u
            if k_old<k_new:
                heapq.heappush(self.U, (k_new, u))
            elif self.g[uy][ux]>self.rhs[uy][ux]:
                self.g[uy][ux]=self.rhs[uy][ux]
                for s in self.get_neighbors(u):
                    self.update_vertex(s)
            else:
                self.g[uy][ux]=float('inf')
                for s in self.get_neighbors(u)+[u]:
                    self.update_vertex(s)
    def update_obstacle(self, obs_pos, robot_pos, new_cost=float('inf')):
        self.km+=self.heuristic(self.start, robot_pos)
        self.start=robot_pos
        self.grid[obs_pos[1]][obs_pos[0]]=new_cost
        self.update_vertex(obs_pos)
        for s in self.get_neighbors(obs_pos):
            self.update_vertex(s)
        self.compute_shortest_path()
    def get_path(self):
        curr=self.start
        path=[curr]
        while curr!=self.goal:
            neighbors=self.get_neighbors(curr)
            s_prime=min(neighbors, key=lambda s: self.cost(curr, s)+self.g[s[1]][s[0]])
            if self.cost(curr, s_prime)+self.g[s_prime[1]][s_prime[0]]==float('inf'):
                return [] #no path found
            curr=s_prime
            if len(path)>self.width*self.height:
                return [] #no path found
            path.append(curr)
        return path

