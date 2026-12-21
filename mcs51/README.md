# Advent of Code 2026 Day 10 — 8051 solver

Intel 8051 assembly solver for Day 10, Icy Expanse. The Day 10 computation runs as 8051 code on ucsim `s51`. `run.py` only embeds the puzzle text, assembles, and starts the simulator.

## Run

Needs `sdcc` (`sdas8051`, `sdld`) and `sdcc-ucsim` (`s51`).

```
python3 run.py example.txt
```

The program prints:

```
P1=48384
P2=11424
```

Pass another puzzle file as the argument to solve that input. Personal Advent of Code input was not available here (login required), so no personal answer is reported.

## What the 8051 program does

Input is blank-line-separated maps of paths (`.`), crystals (`#`), robots (`@`), and shelters (`S`).

- Part 1: fewest single-robot steps so every robot reaches its shelter; print the product of the region totals.
- Part 2: fewest broadcast moves. One direction is sent to every robot in the region; a robot that would hit a crystal stays put. Print the product of the region totals.

The official examples isolate each robot with exactly one shelter. The solver relies on that layout. It prints `ERR ...` if a map breaks the limits below.

## Memory limits

The simulator provides 64 KiB of code and 64 KiB of XRAM. This build uses:

- one region grid of at most 2048 cells, and height at most 32
- at most 4 robots in a region
- at most 64 walkable cells in one robot's compartment
- at most 98304 joint Part 2 states (product of compartment sizes)
- 32-bit products

The official example fits: region grids are 19x7, 25x7, and 25x9; compartments have 17 or 31 cells; the largest joint space is 17^4 = 83521.

A personal input with larger maps, more than 4 robots, or a joint state space above 98304 does not fit this build. Part 1 still needs the grid and compartment limits. Part 2 also needs the joint-state limit, because the search stores dense bitsets in XRAM.
