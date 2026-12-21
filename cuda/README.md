# Advent of Code 2026 Day 10 — Icy Expanse (CUDA)

CUDA solver for Day 10. Each blank-line-separated region is a map of paths (`.`), crystals (`#`), robots (`@`), and shelters (`S`).

- **Part 1.** One instruction moves one robot one step. Robots cannot enter crystals or share a tile. The region score is the fewest moves that put every robot on its own shelter. The answer is the product of the region scores.
- **Part 2.** Broadcast mode: one instruction is sent to every robot in the region. A robot that would hit a crystal stays put, and a robot on a shelter still follows later instructions. The region score is the fewest broadcasts that leave every robot on a shelter at the same time. The answer is the product of those scores.

The shortest-path searches run in device code. The host only parses the maps, uploads each region, and multiplies the returned scores. There is no CPU fallback: the program exits if no CUDA device is available.

Part 1 uses a device breadth-first search for each robot when that robot is alone with one shelter in its walled-off compartment. If a compartment holds several robots, a device A* search moves one robot at a time and scores a state by the cheapest robot-to-shelter matching.

Part 2 uses a device A* search over the joint positions of every robot in the region. The bound is the exact broadcast cost of the most expensive pair of robots, which never overestimates the cost of sheltering the whole group.

## Build

```bash
nvcc -O2 -std=c++17 -ccbin g++-12 -arch=sm_70 solve.cu -o solve
```

CUDA 12.0 needs a host compiler no newer than g++-12. Change `-arch` to match the GPU.

## Run

```bash
./solve example.txt
./solve < example.txt
```

If no CUDA device is present, the program exits without computing an answer.

A correct run on the official example reports region scores `28`, `36`, `48` for Part 1 and `21`, `16`, `34` for Part 2, then:

```
Part 1: 48384
Part 2: 11424
```

Personal puzzle input is not included. Pass that file, or pipe it on stdin, after logging in to Advent of Code.

## Limits

- At most 16 robots in one region, and at most 16 robots in one Part 1 compartment.
- A Part 2 pair table is built only when the two compartments together have at most 4,000,000 position pairs. Larger pairs fall back to the single-robot distance bound, which is weaker but still admissible.
