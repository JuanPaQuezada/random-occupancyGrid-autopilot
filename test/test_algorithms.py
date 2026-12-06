"""Shared conformance tests for every grid pathfinding algorithm.

When a new planner is added, expose it through an adapter and add it to
ALGORITHMS. The same four scenarios will then run against it automatically.
"""

import pytest

from src.d_star_lite import DStarLite
from src.pathfinding_engine import a_star


def run_a_star(grid, start, goal):
    return a_star(cost_map=grid, start=start, goal=goal)


def run_d_star_lite(grid, start, goal):
    planner = DStarLite(start=start, goal=goal, grid=grid)
    return planner.get_path()


# Adapter functions keep the test scenarios independent of planner APIs.
# Add future algorithms here so they inherit all four required scenarios.
ALGORITHMS = [
    pytest.param("A*", run_a_star, id="a-star"),
    pytest.param("D* Lite", run_d_star_lite, id="d-star-lite"),
]


def assert_valid_path(grid, path, start, goal):
    assert path, "the planner should find a route"
    assert path[0] == start
    assert path[-1] == goal

    height, width = len(grid), len(grid[0])
    for x, y in path:
        assert 0 <= x < width and 0 <= y < height, "path leaves the grid"
        assert grid[y][x] != float("inf"), "path crosses an obstacle"

    for current, following in zip(path, path[1:]):
        distance = abs(current[0] - following[0]) + abs(current[1] - following[1])
        assert distance == 1, "path contains a non-adjacent move"


def make_city_grid():
    """Free streets around deterministic rectangular building blocks."""
    grid = [[1.0 for _ in range(20)] for _ in range(20)]
    buildings = [
        (4, 3, 6, 7),
        (10, 2, 13, 6),
        (3, 12, 6, 16),
        (11, 11, 16, 15),
    ]
    for min_x, min_y, max_x, max_y in buildings:
        for y in range(min_y, max_y + 1):
            for x in range(min_x, max_x + 1):
                grid[y][x] = float("inf")
    return grid


@pytest.mark.parametrize("algorithm_name, planner", ALGORITHMS)
def test_manual_simple_case(algorithm_name, planner):
    """A clear, small grid has a direct shortest route."""
    grid = [[1.0 for _ in range(7)] for _ in range(6)]
    start, goal = (1, 1), (5, 4)

    path = planner(grid, start, goal)
    print(f"{algorithm_name}: {path}")

    assert_valid_path(grid, path, start, goal)
    assert len(path) == abs(goal[0] - start[0]) + abs(goal[1] - start[1]) + 1


@pytest.mark.parametrize("algorithm_name, planner", ALGORITHMS)
def test_city_case(algorithm_name, planner):
    """The planner can route through streets around multiple buildings."""
    grid = make_city_grid()
    start, goal = (1, 1), (18, 18)

    path = planner(grid, start, goal)
    print(f"{algorithm_name}: {path}")

    assert_valid_path(grid, path, start, goal)


@pytest.mark.parametrize("algorithm_name, planner", ALGORITHMS)
def test_boundary_case_start_equals_goal(algorithm_name, planner):
    """The smallest valid map and a start equal to the goal are supported."""
    grid = [[1.0]]
    start = goal = (0, 0)

    path = planner(grid, start, goal)
    print(f"{algorithm_name}: {path}")

    assert path == [start]
    assert_valid_path(grid, path, start, goal)


@pytest.mark.parametrize("algorithm_name, planner", ALGORITHMS)
def test_no_solution_case(algorithm_name, planner):
    """A wall spanning the whole map separates start from goal."""
    grid = [[1.0 for _ in range(7)] for _ in range(7)]
    for y in range(7):
        grid[y][3] = float("inf")
    start, goal = (1, 3), (5, 3)

    path = planner(grid, start, goal)
    print(f"{algorithm_name}: {path}")

    assert path == []
