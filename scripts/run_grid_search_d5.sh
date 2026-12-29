#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
g++ -std=c++17 -O2 -Wall -Wextra scripts/grid_search_d5.cpp -o /tmp/w8_grid_search_d5
/tmp/w8_grid_search_d5 | tee data/w8_d5_compare.csv