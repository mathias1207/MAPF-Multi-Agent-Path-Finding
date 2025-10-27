#!/usr/bin/env python3
"""
Script to visualize benchmark solutions.
Converts a benchmark scenario and shows the CBS solution with animation.
"""
import argparse
import sys
from pathlib import Path
from convert_benchmarks import convert_to_project_format
from run_experiments import import_mapf_instance
from cbs import CBSSolver
from independent import IndependentSolver
from prioritized import PrioritizedPlanningSolver
from visualize import Animation


def visualize_benchmark(map_path, scen_path, num_agents, solver_name="CBS", disjoint=True, save_video=None):
    """
    Convert a benchmark and visualize the solution.
    
    Args:
        map_path: Path to .map file
        scen_path: Path to .scen file
        num_agents: Number of agents to use
        solver_name: Solver to use (CBS, Prioritized, Independent)
        disjoint: Use disjoint splitting for CBS
        save_video: Path to save video (None = show interactive)
    """
    # Create temporary instance file
    temp_instance = Path("temp_visualization.txt")
    
    try:
        # Convert to project format
        print(f"🔄 Converting benchmark...")
        actual_agents = convert_to_project_format(map_path, scen_path, temp_instance, num_agents)
        print(f"   ✅ Converted {actual_agents} agents")
        
        # Load instance
        print(f"\n📥 Loading instance...")
        my_map, starts, goals = import_mapf_instance(str(temp_instance))
        
        # Print instance info
        print(f"\n📋 Instance Information:")
        print(f"   Map: {Path(map_path).name}")
        print(f"   Scenario: {Path(scen_path).name}")
        print(f"   Map size: {len(my_map)}x{len(my_map[0])}")
        print(f"   Agents: {len(starts)}")
        print(f"   Solver: {solver_name}")
        
        # Solve
        print(f"\n🤖 Running {solver_name} solver...")
        paths = None
        
        if solver_name == "CBS":
            solver = CBSSolver(my_map, starts, goals)
            paths = solver.find_solution(disjoint)
        elif solver_name == "Prioritized":
            solver = PrioritizedPlanningSolver(my_map, starts, goals)
            paths = solver.find_solution()
        elif solver_name == "Independent":
            solver = IndependentSolver(my_map, starts, goals)
            paths = solver.find_solution()
        else:
            raise ValueError(f"Unknown solver: {solver_name}")
        
        if paths is None:
            print("❌ No solution found!")
            return False
        
        # Visualize
        print(f"\n🎬 Creating visualization...")
        animation = Animation(my_map, starts, goals, paths)
        
        if save_video:
            print(f"   💾 Saving to {save_video}...")
            animation.save(save_video, 1.0)
            print(f"   ✅ Video saved!")
        else:
            print(f"   🎥 Opening interactive viewer...")
            print(f"\n   Controls:")
            print(f"   - Close window to exit")
            print(f"   - Animation shows agents moving to goals")
            print(f"   - Red agents = collision detected")
            animation.show()
        
        return True
        
    except Exception as e:
        print(f"❌ Error: {e}")
        import traceback
        traceback.print_exc()
        return False
        
    finally:
        # Clean up temporary file
        if temp_instance.exists():
            temp_instance.unlink()


def main():
    parser = argparse.ArgumentParser(
        description='Visualize benchmark solutions',
        epilog="""
Examples:
  # Visualize with 5 agents
  python visualize_benchmark.py --map benchmarks/maze-32-32-2.map --scen benchmarks/scen-even/maze-32-32-2-even-1.scen --agents 5
  
  # Save as video
  python visualize_benchmark.py --map benchmarks/maze-32-32-2.map --scen benchmarks/scen-even/maze-32-32-2-even-1.scen --agents 3 --save output.mp4
  
  # Use different solver
  python visualize_benchmark.py --map benchmarks/maze-32-32-2.map --scen benchmarks/scen-even/maze-32-32-2-even-1.scen --agents 4 --solver Prioritized
        """,
        formatter_class=argparse.RawDescriptionHelpFormatter
    )
    
    parser.add_argument('--map', type=str, required=True,
                        help='Path to .map file')
    parser.add_argument('--scen', type=str, required=True,
                        help='Path to .scen file')
    parser.add_argument('--agents', type=int, default=5,
                        help='Number of agents to visualize (default: 5)')
    parser.add_argument('--solver', type=str, default='CBS',
                        choices=['CBS', 'Prioritized', 'Independent'],
                        help='Solver to use (default: CBS)')
    parser.add_argument('--disjoint', action='store_true', default=True,
                        help='Use disjoint splitting for CBS (default: True)')
    parser.add_argument('--save', type=str, default=None,
                        help='Save video to file instead of showing (e.g., output.mp4)')
    
    args = parser.parse_args()
    
    # Check if files exist
    map_path = Path(args.map)
    scen_path = Path(args.scen)
    
    if not map_path.exists():
        print(f"❌ Error: Map file not found: {map_path}")
        sys.exit(1)
    
    if not scen_path.exists():
        print(f"❌ Error: Scenario file not found: {scen_path}")
        sys.exit(1)
    
    # Run visualization
    success = visualize_benchmark(
        map_path,
        scen_path,
        args.agents,
        args.solver,
        args.disjoint,
        args.save
    )
    
    sys.exit(0 if success else 1)


if __name__ == '__main__':
    main()

