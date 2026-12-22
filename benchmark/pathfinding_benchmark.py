from os import wait
from src.d_star_lite import DStarLite
from src.pathfinding_engine import a_star
from src.mazeMapping import Map
import time
import pandas as pd
from pathlib import Path
import matplotlib.pyplot as plt

# adapter functions keep the test scenarios independent of planner APIs.
def d_star_lite(grid, start, goal):
    planner = DStarLite(start=start, goal=goal, grid=grid)
    return planner.get_path()

algorithms={
        "A*": a_star,
        "D* Lite": d_star_lite
}

markers={
        0.1: "o",
        0.2: "s",
        0.3: "^",
        0.4: "D",
        0.5: "P",
        }

color_liners_markers={
        0.1: ("blue", "-"),
        0.2: ("purple", "--"),
        0.3: ("orange", "-."),
        0.4: ("green", ":"),
        0.5: ("red", "-"),
        }




class PathfindingBenchmark:
    def __init__(self, seed, start, goal, width, height, density_rate, hardness_rate):
        self.seed = seed
        self.start = start
        self.goal = goal
        self.width = width
        self.height = height
        self.density_rate = density_rate
        self.hardness_rate = hardness_rate
        self.map=Map(width,height,density_rate,hardness_rate,start,goal,seed)
        self.grid=self.map.generate_map()
        self.count_wall=sum(row.count(float('inf')) for row in self.grid)
        self.wall_proportion=self.count_wall/(width*height)
        self.blocked_ratio_percent=self.wall_proportion*100
    def run_algorithm(self, algorithm_name):
        if algorithm_name not in algorithms:
            raise ValueError(f"Algorithm {algorithm_name} is not supported.")
        algorithm=algorithms.get(algorithm_name)
        start_time=time.perf_counter() #start timer
        path=algorithm(self.grid, self.start, self.goal)
        stop_time=time.perf_counter() #stop  timer
        if path==[] or path is None:
            path_length=None
        else:
            path_length=len(path)-1
        latency_ms=(stop_time-start_time)*1000
        test_latency={"latency_ms": latency_ms, "path_length":path_length, "path": path}
        return test_latency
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
 
    def run_all(self, repeat=1):
        results={}
        records=[]
        for algorithm in algorithms.keys():
            results[algorithm]=self.run_algorithm(algorithm)
            valid=self.validate_path(results[algorithm]["path"])
            results[algorithm+"_valid"]=valid
            records.append({
                "seed": self.seed,
                "start_x": self.start[0],
                "start_y": self.start[1],
                "goal_x": self.goal[0],
                "goal_y": self.goal[1],
                "width": self.width,
                "height": self.height,
                "density_rate": self.density_rate,
                "hardness_rate": self.hardness_rate,
                "algorithm": algorithm,
                "latency_ms": results[algorithm]["latency_ms"],
                "path_length": results[algorithm]["path_length"],
                "valid": valid,
                "repetition": repeat,
                "blocked_cells": self.count_wall,
                "blocked_ratio": self.wall_proportion,
                "blocked_ratio_percent": self.blocked_ratio_percent
            })
        return results, records

if __name__=="__main__":
    all_records=[]
    for dimension in [(20,20),(50,50),(100,100)]:
        width,height=dimension
        for seed in [42, 43, 44]:
            benchmark=PathfindingBenchmark(seed=seed,start=(0,0),goal=(width-1,height-1),width=width,height=height,density_rate=0.2,hardness_rate=0.2)
            for repeat in range(1, 4):
                _, records=benchmark.run_all(repeat=repeat)
                all_records.extend(records)

    print("Benchmarking completed. Results:")
    print("rows:", len(all_records))

    output_dir=Path("benchmark_results")
    output_dir.mkdir(exist_ok=True)
    df=pd.DataFrame(all_records)
    df.to_csv(output_dir / f"pathfinding_benchmark_results.csv", index=False)
    
    # resume window to show the results
    summary=df.groupby(["algorithm","width","height","density_rate"]).agg(
            success_rate=("valid", "mean"),
            p50_latency_ms=("latency_ms", "median"),
            p95_latency_ms=("latency_ms", lambda s: s.quantile(0.95)),
            mean_path_length=("path_length", "mean"),
            )
    print("Summary of results with seed 42, 43, 44 and dimensions 20x20, 50x50, 100x100:")
    print(summary)

    all_records=[]
    for seed in [42, 43, 44]:
        for density_rate in [0.1, 0.2, 0.3,0.4,0.5]:
            for hardness_rate in [0.1, 0.2, 0.3,0.4,0.5]:
                benchmark=PathfindingBenchmark(seed=seed,start=(0,0),goal=(49,49),width=50,height=50,density_rate=density_rate,hardness_rate=hardness_rate)
                for repeat in range(1, 4):
                    _, records=benchmark.run_all(repeat=repeat)
                    all_records.extend(records)
    
    print("Benchmarking completed. Results:")
    print("rows:", len(all_records))
    output_dir=Path("benchmark_results")
    output_dir.mkdir(exist_ok=True)
    df=pd.DataFrame(all_records)    
    df.to_csv(output_dir / f"pathfinding_benchmark_results_density_hardness.csv", index=False)
    summary=df.groupby(["algorithm","density_rate","hardness_rate"]).agg(
            success_rate=("valid", "mean"),
            p50_latency_ms=("latency_ms", "median"),
            p95_latency_ms=("latency_ms", lambda s: s.quantile(0.95)),
            mean_path_length=("path_length", "mean"),
            mean_blocked_ratio=("blocked_ratio", "mean"),
            )
    print("Summary of results with seed 42,43,44 , dimensions 50x50 and varying density and hardness rates:")
    print(summary)
    
    print("Plotting p50 latency vs mean blocked ratio...")
    summary_df = summary.reset_index()

    fig, axes = plt.subplots(
        1, 2, figsize=(12, 5), sharey=True, layout="constrained"
    )

    vmin = summary_df["p50_latency_ms"].min()
    vmax = summary_df["p50_latency_ms"].max()

    for ax, algorithm in zip(axes, summary_df["algorithm"].unique()):
        data = summary_df[summary_df["algorithm"] == algorithm]
        table = data.pivot(
            index="density_rate",
            columns="hardness_rate",
            values="p50_latency_ms",
        ).sort_index().sort_index(axis=1)

        image = ax.imshow(
            table.values,
            origin="lower",
            aspect="auto",
            cmap="magma",
            vmin=vmin,
            vmax=vmax,
        )

        ax.set_xticks(range(len(table.columns)), labels=table.columns)
        ax.set_yticks(range(len(table.index)), labels=table.index)
        ax.set_xlabel("Hardness rate")
        ax.set_title(algorithm)

        for row in range(len(table.index)):
            for col in range(len(table.columns)):
                ax.text(
                    col, row, f"{table.iloc[row, col]:.1f}",
                    ha="center", va="center", color="white",
                )

    axes[0].set_ylabel("Density rate")
    fig.colorbar(image, ax=axes, label="P50 latency (ms)")
    fig.suptitle("Planner latency by map density and hardness")
    plt.show()
