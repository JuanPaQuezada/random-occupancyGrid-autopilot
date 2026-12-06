from collections import deque

class ConnectivityAnalyzer:
    def __init__(self, grid):
        self.grid=grid
        self.width=len(grid[0])
        self.height=len(grid)
        self.adj_list=self.build_adjacency_list()
    def build_adjacency_list(self):
        adj={}
        for y in range(self.height):
            for x in range(self.width):
                if self.grid[y][x]!=float('inf'):
                    neighbors=[]
                    for dx,dy in [(-1,0),(1,0),(0,-1),(0,1)]:
                        nx,ny=x+dx,y+dy
                        if 0<=nx<self.width and 0<=ny<self.height:
                            if self.grid[ny][nx]!=float('inf'):
                                neighbors.append((nx,ny))
                    adj[(x,y)]=neighbors
        return adj
    def bfs_reachable(self, start):
        visited=set()
        queue=deque([start])
        while queue:
            current=queue.popleft()
            if current in visited:
                continue
            visited.add(current)
            for neighbor in self.adj_list.get(current,[]):
                if neighbor not in visited:
                    queue.append(neighbor)
        return visited
    def dfs_explore(self, start_node):
        if start_node not in self.adj_list:
            return []
        visited=set()
        stack=[start_node]
        order=[]
        while stack:
            node=stack.pop()
            if node not in visited:
                visited.add(node)
                order.append(node)
                for neighbor in self.adj_list.get(node,[]):
                    if neighbor not in visited:
                        stack.append(neighbor)
        return order
    def find_connected_components(self):
        global_visited=set()
        components=[]
        for node in self.adj_list.keys():
            if node not in global_visited:
                component=self.bfs_reachable(node)
                components.append(component)
                global_visited.update(component)
        return components
    def find_isolated_zones(self, hospitals):
        covered=set()
        for hospital in hospitals:
            reachable=self.bfs_reachable(hospital)
            covered.update(reachable)
        isolated_zones=[]
        for node in self.adj_list.keys():
            if node not in covered:
                isolated_zones.append(node)
        return isolated_zones

