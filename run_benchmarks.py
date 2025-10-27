#!/usr/bin/python
"""
Script to run benchmarks from Moving AI Lab format on MAPF solvers.
Automatically converts and tests scenarios with different numbers of agents.
"""
import os
import glob
import time
import csv
from pathlib import Path
from convert_benchmarks import convert_to_project_format, read_map_file, read_scen_file
from cbs import CBSSolver
from independent import IndependentSolver
from prioritized import PrioritizedPlanningSolver
from run_experiments import import_mapf_instance
from single_agent_planner import get_sum_of_cost


def run_benchmark_suite(map_path, scen_dir, solver_name="CBS", disjoint=True, 
                        agent_counts=[2, 3, 4, 5, 10, 15, 20], timeout=60):
    """
    Run benchmarks for different numbers of agents.
    
    Args:
        map_path: Path to .map file
        scen_dir: Directory containing .scen files
        solver_name: Name of solver to use (CBS, Prioritized, Independent)
        disjoint: Use disjoint splitting for CBS
        agent_counts: List of agent counts to test
        timeout: Timeout in seconds for each instance
    """
    map_path = Path(map_path)
    scen_dir = Path(scen_dir)
    
    # Get all scenario files
    scen_files = sorted(scen_dir.glob("*.scen"))
    
    if not scen_files:
        print(f"❌ No .scen files found in {scen_dir}")
        return
    
    # Create solver label with exact names
    if solver_name == "CBS":
        solver_label = "Disjoint CBS" if disjoint else "Standard CBS"
    elif solver_name == "Prioritized":
        solver_label = "Prioritized Planning"
    else:
        solver_label = solver_name
    
    print(f"\n{'='*80}")
    print(f"🚀 Running benchmarks for {map_path.name}")
    print(f"   Solver: {solver_label}")
    print(f"   Scenarios: {len(scen_files)}")
    print(f"   Agent counts: {agent_counts}")
    print(f"{'='*80}\n")
    
    # Create results directory
    results_dir = Path("benchmark_results")
    results_dir.mkdir(exist_ok=True)
    
    # Open CSV file for results
    timestamp = time.strftime("%Y%m%d-%H%M%S")
    results_file = results_dir / f"benchmark_{solver_label}_{timestamp}.csv"
    
    with open(results_file, 'w', newline='') as csvfile:
        writer = csv.writer(csvfile)
        writer.writerow([
            'scenario', 'num_agents', 'solver', 'success', 
            'sum_of_cost', 'cpu_time', 'expanded_nodes', 'generated_nodes'
        ])
        
        total_tests = 0
        total_success = 0
        
        # Test each scenario file
        for scen_file in scen_files:
            print(f"\n📋 Testing scenario: {scen_file.name}")
            print("-" * 80)
            
            # Test with different numbers of agents
            for num_agents in agent_counts:
                total_tests += 1
                
                # Create temporary instance file
                temp_instance = results_dir / f"temp_{scen_file.stem}_{num_agents}.txt"
                
                try:
                    # Convert to project format
                    actual_agents = convert_to_project_format(
                        map_path, scen_file, temp_instance, num_agents
                    )
                    
                    if actual_agents < num_agents:
                        print(f"⚠️  Only {actual_agents} agents available in scenario")
                        if actual_agents == 0:
                            continue
                    
                    # Load instance
                    my_map, starts, goals = import_mapf_instance(str(temp_instance))
                    
                    print(f"   Testing with {len(starts)} agents...", end=" ", flush=True)
                    
                    # Run solver with timeout
                    start_time = time.time()
                    success = False
                    paths = None
                    cost = None
                    expanded = None
                    generated = None
                    
                    try:
                        if solver_name == "CBS":
                            solver = CBSSolver(my_map, starts, goals)
                            paths = solver.find_solution(disjoint)
                            expanded = solver.num_of_expanded
                            generated = solver.num_of_generated
                        elif solver_name == "Prioritized":
                            solver = PrioritizedPlanningSolver(my_map, starts, goals)
                            paths = solver.find_solution()
                        elif solver_name == "Independent":
                            solver = IndependentSolver(my_map, starts, goals)
                            paths = solver.find_solution()
                        else:
                            raise ValueError(f"Unknown solver: {solver_name}")
                        
                        if paths is not None:
                            cost = get_sum_of_cost(paths)
                            success = True
                            total_success += 1
                            print(f"✅ Success! Cost: {cost}, Time: {time.time() - start_time:.2f}s")
                        
                    except Exception as e:
                        elapsed = time.time() - start_time
                        if elapsed > timeout:
                            print(f"⏱️  Timeout ({timeout}s)")
                        else:
                            print(f"❌ Failed: {str(e)[:50]}")
                    
                    cpu_time = time.time() - start_time
                    
                    # Write result
                    writer.writerow([
                        scen_file.stem,
                        actual_agents,
                        solver_label,
                        success,
                        cost if cost is not None else 'N/A',
                        f"{cpu_time:.2f}",
                        expanded if expanded is not None else 'N/A',
                        generated if generated is not None else 'N/A'
                    ])
                    csvfile.flush()
                    
                except Exception as e:
                    print(f"❌ Error: {str(e)[:100]}")
                    writer.writerow([
                        scen_file.stem,
                        num_agents,
                        solver_label,
                        False,
                        'N/A',
                        'N/A',
                        'N/A',
                        'N/A'
                    ])
                
                finally:
                    # Clean up temporary file
                    if temp_instance.exists():
                        temp_instance.unlink()
    
    # Print summary
    print(f"\n{'='*80}")
    print(f"📊 BENCHMARK SUMMARY")
    print(f"{'='*80}")
    print(f"Total tests:     {total_tests}")
    print(f"Successful:      {total_success}")
    print(f"Success rate:    {100 * total_success / total_tests:.1f}%")
    print(f"Results saved:   {results_file}")
    print(f"{'='*80}\n")


def main():
    import argparse
    
    parser = argparse.ArgumentParser(
        description='Run benchmarks from Moving AI Lab format'
    )
    parser.add_argument('--map', type=str, 
                        default='benchmarks/maze-32-32-2.map',
                        help='Path to .map file')
    parser.add_argument('--scen-dir', type=str,
                        default='benchmarks/scen-even',
                        help='Directory containing .scen files')
    parser.add_argument('--solver', type=str, default='CBS',
                        choices=['CBS', 'Prioritized', 'Independent'],
                        help='Solver to use')
    parser.add_argument('--standard', action='store_true', default=False,
                        help='Use standard splitting for CBS (default is disjoint)')
    parser.add_argument('--agents', type=str, default='2,3,4,5,10',
                        help='Comma-separated list of agent counts to test')
    parser.add_argument('--timeout', type=int, default=60,
                        help='Timeout in seconds per instance')
    
    args = parser.parse_args()
    
    # Parse agent counts
    agent_counts = [int(x.strip()) for x in args.agents.split(',')]
    
    # Disjoint is True by default, False if --standard is used
    disjoint = not args.standard
    
    run_benchmark_suite(
        args.map,
        args.scen_dir,
        args.solver,
        disjoint,
        agent_counts,
        args.timeout
    )


if __name__ == '__main__':
    main()

