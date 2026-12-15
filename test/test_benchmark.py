import pytest 
from benchmark.pathfinding_benchmark import PathfindingBenchmark
from src.pathfinding_engine import a_star
from types import SimpleNamespace
ALGORITHMS = [
    pytest.param("A*", "a_star", id="a-star"),
    pytest.param("D* Lite", "d_star_lite", id="d-star-lite"),
]

@pytest.fixture
def make_benchmark():
        def _make(grid, start, goal):
            benchmark=PathfindingBenchmark.__new__(PathfindingBenchmark)
            benchmark.grid=grid
            benchmark.start=start
            benchmark.goal=goal
            benchmark.map=SimpleNamespace(
                width=len(grid[0]),
                height=len(grid),
            )
            return benchmark
        return _make

class TestBenchmark:
   

    def test_accept_valid_path(self, make_benchmark):
        grid=[
            [1.0, 1.0, 1.0],
            [1.0, float("inf"), 1.0],
            [1.0, 1.0, 1.0],
        ]
        benchmark=make_benchmark(grid, start=(0, 0), goal=(2, 2))
        valid_path=[(0, 0), (1, 0), (2, 0), (2, 1), (2, 2)]
        assert benchmark.validate_path(valid_path) is True

    def test_reject_path_with_obstacle(self, make_benchmark):
        grid=[
            [1.0, 1.0, 1.0],
            [1.0, float("inf"), 1.0],
            [1.0, 1.0, 1.0],
        ]
        benchmark=make_benchmark(grid, start=(0,0), goal=(2,2))
        path=[(0,0), (1,0), (1,1), (2,1), (2,2)] # path goes through an obstacle at (1,1)
        assert benchmark.validate_path(path) is False
    def test_reject_path_not_neighboring(self, make_benchmark):
        grid=[
            [1.0, 1.0, 1.0],
            [1.0, float("inf"), 1.0],
            [1.0, 1.0, 1.0],
        ]
        benchmark=make_benchmark(grid, start=(0,0), goal=(2,2))
        path=[(0,0), (2,0), (2,2)] #path jumps from (0,0) to (2,0) which are not neighbors
        assert benchmark.validate_path(path) is False
    def test_reject_path_out_grid(self, make_benchmark):
        grid=[
            [1.0, 1.0, 1.0],
            [1.0, float("inf"), 1.0],
            [1.0, 1.0, 1.0],
        ]
        benchmark=make_benchmark(grid,start=(0,0),goal=(2,2))
        path = [(0, 0), (1, 0), (2, 0), (3, 0), (2, 0), (2, 1), (2, 2)] #path goes out of grid at (3,0)
        assert benchmark.validate_path(path) is False
    def test_single_path_start_goal_equals(self, make_benchmark):
        grid=[
            [1.0, 1.0, 1.0],
            [1.0, float("inf"), 1.0],
            [1.0, 1.0, 1.0],
        ]
        benchmark=make_benchmark(grid,start=(0,0),goal=(0,0))
        path=[(0,0)] #path does not start and end at the same point
        assert benchmark.validate_path(path) is True
