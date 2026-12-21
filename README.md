# Advent of Code 2026 Day 10

This repository solves [Day 10: Icy Expanse](https://adventofcode.com/2026/day/10) three ways:

- Fish (`><>`): `day10.fish`
- CUDA: `cuda/solve.cu`
- Intel 8051: `mcs51/day10.asm`

The puzzle input is one or more maps separated by blank lines. Paths are `.`, crystals are `#`, robots are `@`, and shelters are `S`.

- Part 1 moves one robot at a time. For each region, the score is the fewest steps that put every robot on a shelter. The answer is the product of the region scores.
- Part 2 broadcasts one direction to every robot in the region. A robot that would step into a crystal stays put. The region score is the fewest broadcasts that leave every robot on a shelter at the same moment. The answer is the product of those scores.

The official example products are `48384` for Part 1 and `11424` for Part 2. Personal puzzle input is not included; it requires an Advent of Code login.

## Fish

The Fish program reads the puzzle from standard input. It uses the memory addressing of Harpyon's `fish.py`, which is included here.

```bash
python3 fish.py day10.fish < example.txt
```

On the official example this prints:

```
48384
11424
```

`tools/build_day10.py` only lays out the Fish rows. The search itself is `day10.fish`. The official example can take tens of minutes under `fish.py`.

## CUDA

The searches run on the GPU. The host parses the maps and multiplies the scores. There is no CPU fallback.

```bash
cd cuda
nvcc -O2 -std=c++17 -ccbin g++-12 -arch=sm_70 solve.cu -o solve
./solve example.txt
```

Change `-arch` to match the GPU. A correct run prints the region scores, then `Part 1: 48384` and `Part 2: 11424`. This copy was compiled, but it was not run here because no GPU was available. See `cuda/README.md`.

## 8051

The Day 10 computation runs as 8051 assembly on the ucsim simulator `s51`. `mcs51/run.py` embeds the puzzle text, assembles it, and starts the simulator. It needs `sdcc` and `sdcc-ucsim`.

```bash
cd mcs51
python3 run.py example.txt
```

On the official example this prints:

```
P1=48384
P2=11424
```

The 8051 build expects each robot to be alone with one shelter, which is true of the official example. See `mcs51/README.md` for the memory limits.
