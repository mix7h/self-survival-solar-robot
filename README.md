# SSSR Open Build Guide - Self-Survival Solar Robot

A step-by-step guide to build the **Self-Survival Solar Robot** by Team SSSR: a small robot that follows the sun, charges
itself, protects its own battery, avoids obstacles and then goes on patrol.
It runs on an **ATmega16A** programmed in plain C.

Written for a high-school student with little C experience.

## What is here

| Folder | Content |
|---|---|
| `docs/` | The guide (PDF, English) |
| `firmware/` | The final firmware (`SSSR_Final_code.c`) and the six Arduino UNO test sketches in `firmware/tests/` |
| `hardware/` | Bill of materials (`BOM.csv`) |
| `media/` | Photos and diagrams |

## Start here
1. Read the **Safety** chapter of the guide first.
2. Buy the parts in `hardware/BOM.csv` (the guide explains what we built and what we recommend instead).
3. Follow the chapters in order. Every power step has a multimeter check.

## Honest notes
- The firmware was developed **with the help of an AI assistant** and tested on the real robot, version after version.
- The six test sketches in `firmware/tests/` were written for this guide to match the checks we did on each part. They are simple, but run them once on your own board before trusting them.
- Parts marked **"recommended, not tested by us"** in the guide are suggestions we did not build.

## License
Guide: CC BY 4.0 (`LICENSE-docs.md`). Code: MIT (`LICENSE`). Please credit **Team SSSR**.
