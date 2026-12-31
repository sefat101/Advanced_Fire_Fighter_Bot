#!/usr/bin/env python3
"""Runs the simulator in many random rooms and prints a summary.

    g++ -O2 -std=c++17 -Isim/mock -Isrc sim/world.cpp src/*.cpp -o sim/sim
    python3 sim/run_sim.py --runs 1000
"""
import argparse
import os
import statistics
import subprocess
from concurrent.futures import ThreadPoolExecutor

HERE = os.path.dirname(os.path.abspath(__file__))


def run_room(program, room, reach, angle, runs, first_seed):
    def one(seed):
        out = subprocess.run([program, str(seed), room, str(reach), str(angle)], capture_output=True, text=True).stdout
        return [float(v) for v in out.split()]

    with ThreadPoolExecutor(os.cpu_count()) as pool:
        rows = list(pool.map(one, range(first_seed, first_seed + runs)))
    out = [r for r in rows if r[1] == 1]
    pump = sum(r[3] for r in rows)
    return {
        "out": 100 * len(out) / runs,
        "time": statistics.median(r[2] for r in out) if out else float("nan"),
        "pump": pump / runs,
        "target": 100 * sum(r[4] for r in rows) / pump if pump else float("nan"),
        "sprayed": 100 * sum(r[5] >= 0 for r in rows) / runs,
    }


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("--program", default=os.path.join(HERE, "sim"))
    p.add_argument("--runs", type=int, default=200)
    p.add_argument("--seed", type=int, default=5001)
    p.add_argument("--reach", type=float, default=0.5, help="water reach in m")
    p.add_argument("--angle", type=float, default=15, help="angle of the outer sensors in degrees")
    p.add_argument("--rooms", default="front,near,far,mixed,lamp,dark")
    a = p.parse_args()
    print(f"{'room':8}{'fire out':>10}{'median s':>10}{'pump s':>8}{'on target':>11}{'sprayed':>9}")
    for room in a.rooms.split(","):
        r = run_room(a.program, room, a.reach, a.angle, a.runs, a.seed)
        print(f"{room:8}{r['out']:>9.1f}%{r['time']:>10.1f}{r['pump']:>8.1f}{r['target']:>10.0f}%{r['sprayed']:>8.1f}%")
