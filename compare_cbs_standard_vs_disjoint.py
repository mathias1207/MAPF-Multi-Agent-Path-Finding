#!/usr/bin/env python3
"""
Compare Standard CBS vs Disjoint CBS on test instances 1-50
Metrics: Sum of costs, Expanded nodes, Generated nodes
"""
import sys
import time
from pathlib import Path
from cbs import CBSSolver
from single_agent_planner import get_sum_of_cost
import matplotlib.pyplot as plt
import seaborn as sns
import pandas as pd
import numpy as np

# Set style
sns.set_style("whitegrid")

def import_mapf_instance(filename):
    """Import a MAPF instance from file"""
    f = Path(filename)
    if not f.is_file():
        raise BaseException(filename + " does not exist.")
    f = open(filename, 'r')
    # first line: #rows #columns
    line = f.readline()
    rows, columns = [int(x) for x in line.split(' ')]
    rows = int(rows)
    columns = int(columns)
    # #rows lines with the map
    my_map = []
    for r in range(rows):
        line = f.readline()
        my_map.append([])
        for cell in line:
            if cell == '@':
                my_map[-1].append(True)
            elif cell == '.':
                my_map[-1].append(False)
    # #agents
    line = f.readline()
    num_agents = int(line)
    # #agents lines with the start/goal positions
    starts = []
    goals = []
    for a in range(num_agents):
        line = f.readline()
        sx, sy, gx, gy = [int(x) for x in line.split(' ')]
        starts.append((sx, sy))
        goals.append((gx, gy))
    f.close()
    return my_map, starts, goals

def run_cbs_test(filename, disjoint=False):
    """Run CBS on a single instance and return metrics"""
    try:
        my_map, starts, goals = import_mapf_instance(filename)
        
        # Suppress print output temporarily
        import io
        import contextlib
        
        with contextlib.redirect_stdout(io.StringIO()):
            solver = CBSSolver(my_map, starts, goals)
            paths = solver.find_solution(disjoint=disjoint)
        
        return {
            'sum_of_cost': get_sum_of_cost(paths),
            'expanded_nodes': solver.num_of_expanded,
            'generated_nodes': solver.num_of_generated,
            'success': True
        }
    except Exception as e:
        return {
            'sum_of_cost': None,
            'expanded_nodes': None,
            'generated_nodes': None,
            'success': False,
            'error': str(e)
        }

# Run tests
print("="*80)
print("🔬 COMPARING STANDARD CBS vs DISJOINT CBS")
print("="*80)
print("\nTesting instances/test_1.txt to instances/test_50.txt")
print("This may take a few minutes...\n")

results = []

for i in range(1, 51):
    filename = f"instances/test_{i}.txt"
    print(f"Testing {i}/50: {filename}...", end=' ', flush=True)
    
    # Test Standard CBS
    standard_result = run_cbs_test(filename, disjoint=False)
    
    # Test Disjoint CBS
    disjoint_result = run_cbs_test(filename, disjoint=True)
    
    if standard_result['success'] and disjoint_result['success']:
        results.append({
            'instance': filename,
            'test_num': i,
            'standard_cost': standard_result['sum_of_cost'],
            'standard_expanded': standard_result['expanded_nodes'],
            'standard_generated': standard_result['generated_nodes'],
            'disjoint_cost': disjoint_result['sum_of_cost'],
            'disjoint_expanded': disjoint_result['expanded_nodes'],
            'disjoint_generated': disjoint_result['generated_nodes'],
        })
        print(f"✓ (Standard: {standard_result['expanded_nodes']} nodes, Disjoint: {disjoint_result['expanded_nodes']} nodes)")
    else:
        print(f"✗ Failed")

# Create DataFrame
df = pd.DataFrame(results)

# Save results to CSV
df.to_csv("cbs_comparison_standard_vs_disjoint.csv", index=False)
print(f"\n✅ Results saved to: cbs_comparison_standard_vs_disjoint.csv")

# Print statistics
print("\n" + "="*80)
print("📊 COMPARISON STATISTICS")
print("="*80)

print("\n🎯 SUM OF COSTS (Optimality):")
same_cost = (df['standard_cost'] == df['disjoint_cost']).sum()
print(f"  Same cost: {same_cost}/{len(df)} ({100*same_cost/len(df):.1f}%)")
print(f"  Average Standard: {df['standard_cost'].mean():.2f}")
print(f"  Average Disjoint: {df['disjoint_cost'].mean():.2f}")

print("\n📈 EXPANDED NODES (Search Effort):")
avg_standard_exp = df['standard_expanded'].mean()
avg_disjoint_exp = df['disjoint_expanded'].mean()
reduction_exp = (1 - avg_disjoint_exp/avg_standard_exp) * 100
print(f"  Average Standard: {avg_standard_exp:.1f}")
print(f"  Average Disjoint: {avg_disjoint_exp:.1f}")
print(f"  Reduction: {reduction_exp:.1f}% fewer expanded nodes")

print("\n🔢 GENERATED NODES (Total Nodes):")
avg_standard_gen = df['standard_generated'].mean()
avg_disjoint_gen = df['disjoint_generated'].mean()
reduction_gen = (1 - avg_disjoint_gen/avg_standard_gen) * 100
print(f"  Average Standard: {avg_standard_gen:.1f}")
print(f"  Average Disjoint: {avg_disjoint_gen:.1f}")
print(f"  Reduction: {reduction_gen:.1f}% fewer generated nodes")

# Create visualization
fig, axes = plt.subplots(2, 3, figsize=(18, 10))

# ============================================================================
# FIGURE 1: Sum of Costs Comparison (Bar chart)
# ============================================================================
ax1 = axes[0, 0]
x = np.arange(len(df))
width = 0.35

ax1.bar(x - width/2, df['standard_cost'], width, label='Standard CBS', 
        color='#3498db', alpha=0.8)
ax1.bar(x + width/2, df['disjoint_cost'], width, label='Disjoint CBS', 
        color='#e74c3c', alpha=0.8)

ax1.set_xlabel('Test Instance', fontsize=11, fontweight='bold')
ax1.set_ylabel('Sum of Costs', fontsize=11, fontweight='bold')
ax1.set_title('Sum of Costs: Standard vs Disjoint', fontsize=12, fontweight='bold')
ax1.set_xticks(x[::5])
ax1.set_xticklabels(df['test_num'].values[::5])
ax1.legend()
ax1.grid(True, alpha=0.3, axis='y')

# ============================================================================
# FIGURE 2: Expanded Nodes Comparison (Bar chart)
# ============================================================================
ax2 = axes[0, 1]

ax2.bar(x - width/2, df['standard_expanded'], width, label='Standard CBS', 
        color='#3498db', alpha=0.8)
ax2.bar(x + width/2, df['disjoint_expanded'], width, label='Disjoint CBS', 
        color='#e74c3c', alpha=0.8)

ax2.set_xlabel('Test Instance', fontsize=11, fontweight='bold')
ax2.set_ylabel('Expanded Nodes', fontsize=11, fontweight='bold')
ax2.set_title('Expanded Nodes: Standard vs Disjoint', fontsize=12, fontweight='bold')
ax2.set_xticks(x[::5])
ax2.set_xticklabels(df['test_num'].values[::5])
ax2.legend()
ax2.grid(True, alpha=0.3, axis='y')
ax2.set_yscale('log')

# ============================================================================
# FIGURE 3: Generated Nodes Comparison (Bar chart)
# ============================================================================
ax3 = axes[0, 2]

ax3.bar(x - width/2, df['standard_generated'], width, label='Standard CBS', 
        color='#3498db', alpha=0.8)
ax3.bar(x + width/2, df['disjoint_generated'], width, label='Disjoint CBS', 
        color='#e74c3c', alpha=0.8)

ax3.set_xlabel('Test Instance', fontsize=11, fontweight='bold')
ax3.set_ylabel('Generated Nodes', fontsize=11, fontweight='bold')
ax3.set_title('Generated Nodes: Standard vs Disjoint', fontsize=12, fontweight='bold')
ax3.set_xticks(x[::5])
ax3.set_xticklabels(df['test_num'].values[::5])
ax3.legend()
ax3.grid(True, alpha=0.3, axis='y')
ax3.set_yscale('log')

# ============================================================================
# FIGURE 4: Scatter plot - Costs
# ============================================================================
ax4 = axes[1, 0]

ax4.scatter(df['standard_cost'], df['disjoint_cost'], alpha=0.6, s=80, 
           color='#9b59b6', edgecolors='black', linewidth=0.5)
min_val = min(df['standard_cost'].min(), df['disjoint_cost'].min())
max_val = max(df['standard_cost'].max(), df['disjoint_cost'].max())
ax4.plot([min_val, max_val], [min_val, max_val], 'k--', alpha=0.5, linewidth=2)

ax4.set_xlabel('Standard CBS Cost', fontsize=11, fontweight='bold')
ax4.set_ylabel('Disjoint CBS Cost', fontsize=11, fontweight='bold')
ax4.set_title('Cost Comparison (Scatter)', fontsize=12, fontweight='bold')
ax4.grid(True, alpha=0.3)

# ============================================================================
# FIGURE 5: Scatter plot - Expanded Nodes
# ============================================================================
ax5 = axes[1, 1]

ax5.scatter(df['standard_expanded'], df['disjoint_expanded'], alpha=0.6, s=80, 
           color='#f39c12', edgecolors='black', linewidth=0.5)
min_val = min(df['standard_expanded'].min(), df['disjoint_expanded'].min())
max_val = max(df['standard_expanded'].max(), df['disjoint_expanded'].max())
ax5.plot([min_val, max_val], [min_val, max_val], 'k--', alpha=0.5, linewidth=2, label='Equal')
ax5.plot([min_val, max_val], [min_val*0.5, max_val*0.5], 'g--', alpha=0.5, linewidth=1.5, label='50% reduction')

ax5.set_xlabel('Standard CBS Expanded', fontsize=11, fontweight='bold')
ax5.set_ylabel('Disjoint CBS Expanded', fontsize=11, fontweight='bold')
ax5.set_title('Expanded Nodes Comparison (Scatter)', fontsize=12, fontweight='bold')
ax5.legend()
ax5.grid(True, alpha=0.3)
ax5.set_xscale('log')
ax5.set_yscale('log')

# ============================================================================
# FIGURE 6: Scatter plot - Generated Nodes
# ============================================================================
ax6 = axes[1, 2]

ax6.scatter(df['standard_generated'], df['disjoint_generated'], alpha=0.6, s=80, 
           color='#1abc9c', edgecolors='black', linewidth=0.5)
min_val = min(df['standard_generated'].min(), df['disjoint_generated'].min())
max_val = max(df['standard_generated'].max(), df['disjoint_generated'].max())
ax6.plot([min_val, max_val], [min_val, max_val], 'k--', alpha=0.5, linewidth=2, label='Equal')
ax6.plot([min_val, max_val], [min_val*0.5, max_val*0.5], 'g--', alpha=0.5, linewidth=1.5, label='50% reduction')

ax6.set_xlabel('Standard CBS Generated', fontsize=11, fontweight='bold')
ax6.set_ylabel('Disjoint CBS Generated', fontsize=11, fontweight='bold')
ax6.set_title('Generated Nodes Comparison (Scatter)', fontsize=12, fontweight='bold')
ax6.legend()
ax6.grid(True, alpha=0.3)
ax6.set_xscale('log')
ax6.set_yscale('log')

plt.tight_layout()

# Save figure
output_path = "cbs_standard_vs_disjoint_comparison.png"
plt.savefig(output_path, dpi=300, bbox_inches='tight', facecolor='white')
print(f"\n✅ Comparison graphs saved: {output_path}")
print("="*80 + "\n")

plt.show()

