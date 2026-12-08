import os
os.chdir("../../..")
import random

"""ExperimentSupervisor controller."""
from realm_tools.robot_lib.my_robot import MyRobot

maze_file = 'simulation/worlds/environments/labs/maze6.xml'

# create the robot/supervisor instance.
robot = MyRobot()

# Loads the environment from the maze file
robot.load_environment(maze_file)

# Show basic robot/supervisor functions
robot.move_to_start()

map = {
    0: (True, False, False, True),
    1: (True, False, False, False),
    2: (True, False, True, False),
    3: (True, False, False, False),
    4: (True, True, False, False),

    5: (False, True, True, True),
    6: (False, False, False, True),
    7: (True, False, True, False),
    8: (False, True, True, False),
    9: (False, True, False, True),

    10: (True, False, False, True),
    11: (False, True, True, False),
    12: (True, False, False, True),
    13: (True, True, False, False),
    14: (False, True, False, True),

    15: (False, True, False, True),
    16: (True, False, False, True),
    17: (False, True, True, False),
    18: (False, True, False, True),
    19: (False, True, False, True),

    20: (False, False, True, True),
    21: (False, False, True, False),
    22: (True, True, True, False),
    23: (False, False, True, True),
    24: (False, True, True, False),
}

width, height = 5, 5
start_cell = 11
goal_cell = 24

print(robot.starting_position)
grid = robot.build_wavefront_grid(map)
robot.print_wavefront_grid(grid)

start_rc = robot.to_expanded(start_cell, width)
goal_rc = robot.to_expanded(goal_cell, width)

robot.wavefront_fill(grid, goal_rc)
robot.print_wavefront_grid(grid)

extended_path = robot.expanded_path(grid, start_rc, goal_rc)
print("Extended path:", extended_path)

path_rcs = robot.expanded_path_to_cells(extended_path)
print("Path cells: ", path_rcs)
print("Path length: ", len(path_rcs))

print(robot.get_compass_reading())
robot.follow_path(path_rcs)
