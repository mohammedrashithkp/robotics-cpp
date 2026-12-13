# Robotics C++ — From Scratch

A collection of robotics simulations built offline in C++17, no external
libraries beyond the standard library. Each challenge is self-contained
and documents its own design decisions and lessons learned.

## Challenges

| # | Challenge | Skills | Status |
|---|-----------|--------|--------|
| 01 | [Pure Pursuit diff-drive simulator](challenge01-pure-pursuit/) | Kinematics, frame transforms, Pure Pursuit, closed-path termination | ✅ |
| 02 | Obstacle avoidance | Reactive control, lookahead collision checks | 🔜 |
| 03 | Pluggable controllers | Interfaces, controller/plant separation | 🔜 |

## Build

Each challenge has its own `README.md` with build and run instructions.
All use only `g++` and the C++17 standard library.

## Why this repo exists

I'm a mechanical engineering graduate building robotics software fluency
from first principles — deriving the math on paper, implementing it in C++,
and debugging the failure modes myself. See each challenge's `progress.md`
for the day-by-day log.