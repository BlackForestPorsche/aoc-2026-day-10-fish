# Advent of Code 2026 Day 10 in Fish

This repository solves [Day 10: Icy Expanse](https://adventofcode.com/2026/day/10) with a program written in [><>](https://esolangs.org/wiki/Fish), pronounced "Fish".

The puzzle input is one or more maps separated by blank lines. Paths are `.`, crystals are `#`, robots are `@`, and shelters are `S`.

- Part 1 moves one robot at a time. For each region, the solver adds the fewest steps that put every robot on a shelter, then multiplies those region totals.
- Part 2 broadcasts one direction to every robot in the region. A robot that would step into a crystal stays put. The region score is the fewest broadcasts that leave every robot on a shelter at the same moment. Those region scores are multiplied together.

`day10.fish` reads the puzzle from standard input and prints the Part 1 product, then the Part 2 product.

## Run

The program uses the memory addressing of Harpyon's `fish.py` interpreter. A copy of that interpreter is in `fish.py`.

```bash
python3 fish.py day10.fish < example.txt
```

On the official example this prints:

```
48384
11424
```

The example maps keep each robot in its own compartment, so the Part 1 search is one shortest path per robot. To run a personal puzzle input, save it as `input.txt` and pass that file instead. Personal inputs are only available after logging in to Advent of Code, and this repository does not include one.

`tools/build_day10.py` only lays out the Fish rows and jump targets. The search itself is `day10.fish`.

```bash
python3 tools/build_day10.py
```

The official example can take tens of minutes under `fish.py`, because the broadcast search is written as Fish jumps rather than a native loop.
