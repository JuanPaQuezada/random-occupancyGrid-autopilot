import heapq
from collections import deque

class EmergencyDispatchMatcher:
    def __init__(self, grid, stations, incidents):
        self.grid = grid
        self.height = len(grid)
        self.width = len(grid[0])
        self.stations = stations
        self.incidents = incidents

    def dijkstra_shortest_path(self, start, goal):
        sx, sy = start
        gx, gy = goal
        if self.grid[sy][sx] == float('inf') or self.grid[gy][gx] == float('inf'):
            return float('inf'), []

        pq = [(0.0, start)]
        distances = {start: 0.0}
        parent = {start: None}

        while pq:
            curr_dist, u = heapq.heappop(pq)

            if u == goal:
                path = []
                curr = goal
                while curr is not None:
                    path.append(curr)
                    curr = parent[curr]
                path.reverse()
                return curr_dist, path

            if curr_dist > distances.get(u, float('inf')):
                continue

            ux, uy = u
            for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                nx, ny = ux + dx, uy + dy
                if 0 <= nx < self.width and 0 <= ny < self.height:
                    weight = self.grid[ny][nx]
                    if weight != float('inf'):
                        v = (nx, ny)
                        new_dist = curr_dist + weight
                        if new_dist < distances.get(v, float('inf')):
                            distances[v] = new_dist
                            parent[v] = u
                            heapq.heappush(pq, (new_dist, v))

        return float('inf'), []

    def is_bipartite_graph(self, adj_bipartite):
        color = {}
        for node in adj_bipartite:
            if node not in color:
                color[node] = 0
                queue = deque([node])
                while queue:
                    u = queue.popleft()
                    for v in adj_bipartite.get(u, []):
                        if v not in color:
                            color[v] = 1 - color[u]
                            queue.append(v)
                        elif color[v] == color[u]:
                            return False
        return True

    def max_bipartite_matching(self, reachability_adj):
        match_incident = {}

        def dfs_augment(u, visited):
            for v in reachability_adj.get(u, []):
                if not visited[v]:
                    visited[v] = True
                    if v not in match_incident or dfs_augment(match_incident[v], visited):
                        match_incident[v] = u
                        return True
            return False

        for u in range(len(self.stations)):
            visited = [False] * len(self.incidents)
            dfs_augment(u, visited)

        matching = [(u, v) for v, u in match_incident.items()]
        saturated_stations = {u for u, _ in matching}
        unsaturated_stations = set(range(len(self.stations))) - saturated_stations
        return matching, saturated_stations, unsaturated_stations

    def optimal_cost_assignment(self):
        num_s = len(self.stations)
        num_i = len(self.incidents)
        cost_matrix = [[float('inf')] * num_i for _ in range(num_s)]
        paths_cache = {}
        reachability_adj = {u: [] for u in range(num_s)}

        for u, st in enumerate(self.stations):
            for v, inc in enumerate(self.incidents):
                dist, path = self.dijkstra_shortest_path(st, inc)
                cost_matrix[u][v] = dist
                paths_cache[(u, v)] = path
                if dist < float('inf'):
                    reachability_adj[u].append(v)

        INF_COST = 1e9
        n = num_s
        m = num_i
        u_pot = [0.0] * (n + 1)
        v_pot = [0.0] * (m + 1)
        p = [0] * (m + 1)
        way = [0] * (m + 1)

        for i in range(1, n + 1):
            p[0] = i
            j0 = 0
            minv = [float('inf')] * (m + 1)
            used = [False] * (m + 1)
            while True:
                used[j0] = True
                i0 = p[j0]
                delta = float('inf')
                j1 = 0
                for j in range(1, m + 1):
                    if not used[j]:
                        raw_c = cost_matrix[i0 - 1][j - 1]
                        c = raw_c if raw_c < float('inf') else INF_COST
                        cur = c - u_pot[i0] - v_pot[j]
                        if cur < minv[j]:
                            minv[j] = cur
                            way[j] = j0
                        if minv[j] < delta:
                            delta = minv[j]
                            j1 = j
                for j in range(m + 1):
                    if used[j]:
                        u_pot[p[j]] += delta
                        v_pot[j] -= delta
                    else:
                        minv[j] -= delta
                j0 = j1
                if p[j0] == 0:
                    break
            while True:
                j1 = way[j0]
                p[j0] = p[j1]
                j0 = j1
                if j0 == 0:
                    break

        assignments = []
        total_cost = 0.0
        for j in range(1, m + 1):
            if p[j] != 0:
                u_idx = p[j] - 1
                v_idx = j - 1
                c = cost_matrix[u_idx][v_idx]
                if c < float('inf'):
                    assignments.append((u_idx, v_idx, c))
                    total_cost += c

        return assignments, total_cost, paths_cache, reachability_adj
