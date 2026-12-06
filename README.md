# Rubik's Cube Solver

[![make.fun](https://img.shields.io/badge/make.fun-bounty-blue)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206)
[![make.fun](https://img.shields.io/badge/make.fun-solver-green)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206)
[![make.fun](https://img.shields.io/badge/make.fun-two--phase-orange)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206)

A from-scratch two-phase (Kociemba) Rubik's Cube solver in a single `main.ts`
(Node 22, no dependencies). It reads ten scrambled cubes from `/input/<id>/cube.txt`
and writes a short solving move sequence to `/output/<id>/solution.txt` for each.

How it works: a cubie model (8 corners, 12 edges) with move tables derived from
the cube geometry; phase 1 reaches the subgroup H (oriented corners and edges,
slice edges in place) and phase 2 solves from inside H. Both phases are IDA*
over pruning tables built at startup by BFS, strengthened with combined tables
((corner twist, edge flip) for phase 1; (corner perm, slice) and (edge perm,
slice) for phase 2). Many phase-1 solutions are collected and each is completed
in phase 2, keeping the shortest total. All work is budgeted in nodes, never in
wall time, so two runs write byte-identical outputs.

Practice set (kit grade-local): score 632291, all 10 instances answered, about
18 s of the 60 s wall budget.
