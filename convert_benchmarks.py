#!/usr/bin/python
"""
Script to convert Moving AI Lab benchmarks (.map + .scen) to the project's format.
"""
import argparse
from pathlib import Path


def read_map_file(map_path):
    """Read a Moving AI Lab .map file and convert to project format."""
    with open(map_path, 'r') as f:
        lines = f.readlines()
    
    # Parse header
    map_type = lines[0].strip().split()[1]  # "type octile"
    height = int(lines[1].strip().split()[1])  # "height 32"
    width = int(lines[2].strip().split()[1])   # "width 32"
    # lines[3] is "map"
    
    # Parse map grid (starting from line 4)
    grid = []
    for i in range(4, 4 + height):
        row = lines[i].strip()
        grid.append(row)
    
    return width, height, grid


def read_scen_file(scen_path):
    """Read a Moving AI Lab .scen file and extract scenarios."""
    with open(scen_path, 'r') as f:
        lines = f.readlines()
    
    scenarios = []
    # Skip first line (version header)
    for line in lines[1:]:
        parts = line.strip().split('\t')
        if len(parts) < 9:
            continue
        
        # Format: bucket map height width start_x start_y goal_x goal_y optimal_length
        bucket = int(parts[0])
        map_name = parts[1]
        map_height = int(parts[2])
        map_width = int(parts[3])
        start_x = int(parts[4])
        start_y = int(parts[5])
        goal_x = int(parts[6])
        goal_y = int(parts[7])
        optimal_length = float(parts[8])
        
        scenarios.append({
            'bucket': bucket,
            'map_name': map_name,
            'start': (start_y, start_x),  # Note: swap x,y for row,col format
            'goal': (goal_y, goal_x),
            'optimal_length': optimal_length
        })
    
    return scenarios


def convert_to_project_format(map_path, scen_path, output_path, num_agents=None):
    """
    Convert Moving AI Lab format to project format.
    
    Args:
        map_path: Path to .map file
        scen_path: Path to .scen file
        output_path: Path to output file
        num_agents: Number of agents to use (None = use all scenarios)
    """
    # Read map
    width, height, grid = read_map_file(map_path)
    
    # Read scenarios
    scenarios = read_scen_file(scen_path)
    
    # Limit number of agents if specified
    if num_agents is not None:
        scenarios = scenarios[:num_agents]
    
    # Write to output file in project format
    with open(output_path, 'w') as f:
        # Write dimensions
        f.write(f"{height} {width}\n")
        
        # Write grid (convert @/. format with spaces)
        for row in grid:
            formatted_row = ' '.join(row) + ' \n'
            f.write(formatted_row)
        
        # Write number of agents
        f.write(f"{len(scenarios)}\n")
        
        # Write start and goal positions for each agent
        for scen in scenarios:
            start_row, start_col = scen['start']
            goal_row, goal_col = scen['goal']
            f.write(f"{start_row} {start_col} {goal_row} {goal_col}\n")
    
    print(f"✅ Converted {len(scenarios)} agents from {scen_path.name} to {output_path.name}")
    return len(scenarios)


def main():
    parser = argparse.ArgumentParser(
        description='Convert Moving AI Lab benchmarks to project format'
    )
    parser.add_argument('--map', type=str, required=True,
                        help='Path to .map file')
    parser.add_argument('--scen', type=str, required=True,
                        help='Path to .scen file')
    parser.add_argument('--output', type=str, required=True,
                        help='Output file path')
    parser.add_argument('--agents', type=int, default=None,
                        help='Number of agents to use (default: all scenarios)')
    
    args = parser.parse_args()
    
    map_path = Path(args.map)
    scen_path = Path(args.scen)
    output_path = Path(args.output)
    
    if not map_path.exists():
        print(f"❌ Error: Map file not found: {map_path}")
        return
    
    if not scen_path.exists():
        print(f"❌ Error: Scenario file not found: {scen_path}")
        return
    
    # Create output directory if needed
    output_path.parent.mkdir(parents=True, exist_ok=True)
    
    convert_to_project_format(map_path, scen_path, output_path, args.agents)


if __name__ == '__main__':
    main()

