import numpy as np 
import matplotlib.pyplot as plt 
from matplotlib.animation import FuncAnimation

import sys
from pathlib import Path

def parse_mapfile(filename):
    with open(filename, 'r') as file:
        assert file.readline().strip() == 'N', "Expected 'N' in the first line"
        x_size, y_size = map(int, file.readline().strip().split(','))
        
        assert file.readline().strip() == 'C', "Expected 'C' in the third line"
        collision_threshold = int(file.readline().strip())
        
        assert file.readline().strip() == 'R', "Expected 'R' in the fifth line"
        robotX, robotY = map(int, file.readline().strip().split(','))

        assert file.readline().strip() == 'T', "Expected 'T' in the seventh line"
        target_trajectory = []
        line = file.readline().strip()
        while line != 'M':
            x, y = map(float, line.split(','))
            target_trajectory.append({'x': x, 'y': y})
            line = file.readline().strip()
        
        costmap = []
        for line in file:
            row = list(map(float, line.strip().split(',')))
            costmap.append(row)
        
        costmap = np.asarray(costmap).T
    
    return x_size, y_size, collision_threshold, robotX, robotY, target_trajectory, costmap

def parse_robot_trajectory_file(filename):
    robot_trajectory = []
    with open(filename, 'r') as file:
        for line in file:
            t, x, y = map(int, line.strip().split(','))
            robot_trajectory.append({'t': t, 'x': x, 'y': y})
    
    return robot_trajectory

# SPEEDUP = 5000000000

if __name__ == "__main__":
    if len(sys.argv) not in (2, 3):
        print("Usage: python visualizer.py <map filename> [robot trajectory filename]")
        sys.exit(1)
    
    map_path = Path(sys.argv[1])
    x_size, y_size, collision_threshold, robotX, robotY, target_trajectory, costmap = parse_mapfile(map_path)

    if len(sys.argv) == 3:
        robot_trajectory_path = Path(sys.argv[2])
    else:
        project_dir = Path(__file__).resolve().parents[1]
        robot_trajectory_path = project_dir / "output" / f"robot_trajectory_{map_path.stem}.txt"

    print(f"Reading robot trajectory from: {robot_trajectory_path}")
    robot_trajectory = parse_robot_trajectory_file(robot_trajectory_path)

    fig, ax = plt.subplots()
    
    ax.imshow(costmap)
    
    line1, = ax.plot([], [], lw=2, marker='o', color='b', label='robot')
    line2, = ax.plot([], [], lw=2, marker='o', color='r', label='target')
    
    def init():
        line1.set_data([], [])
        line2.set_data([], [])
        return line1, line2
    
    def update(frame):
        line1.set_data([p['x'] for p in robot_trajectory[:frame+1]], [p['y'] for p in robot_trajectory[:frame+1]])
        
        t = robot_trajectory[frame]['t']
        line2.set_data([p['x'] for p in target_trajectory[:t]], [p['y'] for p in target_trajectory[:t]])
        
        # plt.pause((robot_trajectory[frame+1]['t']-robot_trajectory[frame]['t'])/SPEEDUP)
        
        return line1, line2
    
    ani = FuncAnimation(fig, update, frames=range(0, len(robot_trajectory)-1, 10), init_func=init, blit=False, interval=0)

    plt.legend()
    plt.show()
