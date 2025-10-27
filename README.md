# Multi-Agent Path Finding (MAPF) Project

## Overview

This project implements and compares several Multi-Agent Path Finding (MAPF) algorithms as part of the "Introduction to AI" course. It includes complete implementations of three solvers with advanced algorithmic improvements and comprehensive comparative analysis.

## Implemented Algorithms

### 1. **Independent Planning**
- Independent planning for each agent
- Fast but generates collisions
- File: `independent.py`

### 2. **Prioritized Planning**
- Sequential planning with priorities
- Avoids collisions via constraints
- Failure handling with temporal horizon
- Files: `prioritized.py`, `single_agent_planner.py`

### 3. **Standard CBS (Conflict-Based Search)**
- Optimal and complete algorithm
- Constraint Tree (CT) search
- Standard splitting (2 branches per conflict)
- File: `cbs.py`

### 4. **Disjoint CBS**
- Enhanced CBS with positive constraints
- Search space reduction via lazy implicit propagation
- Up to **60% fewer nodes** on difficult instances
- Guarantees same optimal solutions as Standard CBS
- File: `cbs.py` (parameter `disjoint=True`)

## Implemented Features

### Space-Time A*
- A* extended to temporal dimension
- Handles vertex, edge, and goal constraints
- Supports positive constraints (Disjoint CBS)
- Intelligent wait action

### Collision Detection
- Vertex collisions (same position, same time)
- Edge collisions (position swapping)
- Complete solution validation

### CBS Improvements
- ✅ **Intelligent conflict selection** (cardinal conflicts)
- ✅ **Lazy implicit constraints** (Disjoint CBS)
- ✅ **Positive constraints** (disjoint splitting)
- ✅ **Optimized constraint tables**

## Usage

### Installation
```bash
# Requirements: Python 3.7+ with numpy, matplotlib, pandas, seaborn
pip install numpy matplotlib pandas seaborn
```

### Basic Execution
```bash
# Test with Standard CBS
python run_experiments.py --instance instances/exp1.txt --solver CBS

# Test with Disjoint CBS (default)
python run_experiments.py --instance instances/exp1.txt --solver CBS --disjoint

# Test with Prioritized Planning
python run_experiments.py --instance instances/exp1.txt --solver Prioritized

# Visualization
python visualize.py --instance instances/exp1.txt --solver CBS
```

### Benchmarking (Task 5)
```bash
# Benchmark Prioritized Planning
python run_benchmarks.py --solver Prioritized --agents 2,3,4,5

# Benchmark Standard CBS
python run_benchmarks.py --solver CBS --standard --agents 2,3,4,5

# Benchmark Disjoint CBS
python run_benchmarks.py --solver CBS --agents 2,3,4,5

# Complete comparison
python compare_cbs_standard_vs_disjoint.py
python compare_without_outlier.py  # Without outliers
```

### Moving AI Lab Benchmarks Visualization
```bash
# Visualize a maze-32-32-2 scenario
python visualize_benchmark.py --map benchmarks/maze-32-32-2.map \
                              --scen benchmarks/scen-even/maze-32-32-2-even-1.scen \
                              --agents 5
```

## Project Structure

```
PROJECT/
├── README.md                 # Documentation (this file)
├── handout.pdf              # Project specification
│
├── run_experiments.py       # Main execution script
├── run_benchmarks.py        # Benchmarking script (Task 5)
├── visualize.py             # Solution visualization
├── visualize_benchmark.py   # Moving AI benchmark visualization
│
├── cbs.py                   # Standard + Disjoint CBS (Tasks 3 & 4)
├── prioritized.py           # Prioritized Planning (Task 2)
├── independent.py           # Independent Planning (baseline)
├── single_agent_planner.py  # Space-Time A* (Task 1)
│
├── compare_cbs_standard_vs_disjoint.py  # Detailed CBS comparison script
│
├── instances/               # Test instances (test_1 to test_50)
│   ├── exp*.txt            # Example instances
│   ├── test_*.txt          # 50 test instances
│   └── min-sum-of-cost.csv # Optimal solutions reference
│
├── benchmarks/              # Moving AI Lab benchmarks (Task 5)
│   ├── maze-32-32-2.map    # 32×32 map
│   └── scen-even/          # 25 test scenarios
│
└── results/                 # All results and analysis
    ├── comparison_table.png                        # Task 4: Main comparison table
    ├── comparison_table_no_outlier.png             # Task 4: Without test_47
    ├── expanded_scatter.png                        # Task 4: Scatter plot
    ├── cbs_standard_vs_disjoint_comparison.png     # Task 4: Detailed graphs
    ├── cbs_comparison_standard_vs_disjoint.csv     # Task 4: Raw data
    │
    └── benchmark_results/   # Task 5: Moving AI Lab results
        ├── comparison_clean.png
        ├── comparison_lines.png
        └── benchmark_*.csv  # CSV data
```


### Task 5: Moving AI Lab Benchmarks (maze-32-32-2)

On academic Moving AI Lab benchmarks:
- **100 tested instances** (25 scenarios × 4 agent counts)
- **Nearly identical performance** between Standard and Disjoint CBS
- Average: ~5 expanded nodes for both
- Explanation: Low-conflict scenarios in these mazes

## Tests and Validation

✅ **50/50 test_*.txt instances**: Optimal solutions verified
✅ **100% success rate** on maze-32-32-2 benchmarks
✅ **No collisions** detected in final solutions
✅ **Statistical validation**: Wilcoxon test (p < 0.01)


## Visualizations

The project generates several analysis graphs:
- `results/comparison_table.png` - Standard vs Disjoint comparison table
- `results/expanded_scatter.png` - Per-instance scatter plot
- `results/comparison_table_no_outlier.png` - Without outliers (test_47)
- `results/benchmark_results/` - Task 5 benchmark graphs

## Performance Analysis

### Distribution Breakdown (50 instances)
- **Disjoint CBS better**: 15 instances (30%)
- **Equal performance**: 31 instances (62%)
- **Standard CBS better**: 4 instances (8%)

### Notable Cases
- **test_47**: Outlier case showing 88% reduction (57,399 → 6,745 nodes)
- **test_42**: 80% reduction (987 → 198 nodes)
- **test_41**: 55% reduction (351 → 159 nodes)
- **test_8**: 65% reduction (320 → 111 nodes)


## Author

Mathias Goldmann - Semester 6 AI

## 🔗 References

- Sharon, G., et al. (2015). "Conflict-Based Search for Optimal Multi-Agent Path Finding"
- Sharon, G., et al. (2015). "The Increasing Cost Tree Search for Optimal Multi-Agent Pathfinding"
- Stern, R., et al. (2019). "Multi-Agent Pathfinding: Definitions, Variants, and Benchmarks"
- Gange, G., et al. (2019). "Lazy CBS: Implicit Constraint Generation for Conflict-Based Search"
- Moving AI Lab Benchmarks: https://movingai.com/benchmarks/

---