from realm_tools.robot_lib.hambot import HamBot
from collections import deque
import math

class MyRobot(HamBot):
    def __init__(self):
        HamBot.__init__(self)

    # Saturation function for motor speed
    def saturation(self, speed):
        P = 0.8
        if speed > P * self.max_motor_velocity:
            speed = P * self.max_motor_velocity
        elif speed < P * -self.max_motor_velocity:
            speed = P * -self.max_motor_velocity
        return speed

    # Drives the robot in a straight line for a specified distance at a specified speed (in rad/sec)
    def drive_straight(self, distance, speed):
        # Caps the robots speed to max velocity
        if speed > self.max_motor_velocity:
            speed = self.max_motor_velocity
        # Records the initial time and encoder readings of the robot's wheels
        time_initial = self.experiment_supervisor.getTime()
        left_motor_initial_angle = self.get_left_motor_encoder_reading()
        right_motor_initial_angle = self.get_right_motor_encoder_reading()
        while self.experiment_supervisor.step(self.timestep) != -1:

            # Reads and Prints Robot's Encoder Readings
            print("Motor Encoder Readings: ", self.get_encoder_readings())

            # Reads and Prints Robot's Lidar Readings Relative to Robot's Position
            print("Lidar Front Reading", self.get_lidar_range_image()[180])
            print("Lidar Left Reading", self.get_lidar_range_image()[90])
            print("Lidar Rear Reading", self.get_lidar_range_image()[0])
            print("Lidar Right Reading", self.get_lidar_range_image()[270])
            print("Simulation Time", self.experiment_supervisor.getTime())
            print("Compass Reading", self.get_compass_reading())

            # Sets the robot's motor velocity to 18 rad/sec
            self.set_right_motor_velocity(speed)
            self.set_left_motor_velocity(speed)

            # Calculates distance the wheel has turned since beginning of simulation
            distance_left_wheel_traveled = self.wheel_radius * (self.get_left_motor_encoder_reading() - left_motor_initial_angle)
            distance_right_wheel_traveled = self.wheel_radius * (self.get_right_motor_encoder_reading() - right_motor_initial_angle)
            travel_time = self.experiment_supervisor.getTime() - time_initial

            wheel_distance_average = (distance_left_wheel_traveled + distance_right_wheel_traveled) / 2

            # Error region based on speed
            error_region = 0.03 * speed * self.wheel_radius
            # Stops the robot after the robot moves a distance of 1.5 meters
            if distance + error_region > wheel_distance_average > distance - error_region:
                print(f"Time to travel {distance} meters:{travel_time:.2f}")
                self.stop()
                break

    # Turns the robot in place by a specified angle (in degrees) at a specified speed (in rad/sec)
    def turn_in_place(self, angle, speed):
        # Caps the robots speed to max velocity
        if speed > self.max_motor_velocity:
            speed = self.max_motor_velocity
        # Records the initial time and encoder readings of the robot's wheels
        time_initial = self.experiment_supervisor.getTime()
        left_motor_initial_angle = self.get_left_motor_encoder_reading()
        right_motor_initial_angle = self.get_right_motor_encoder_reading()
        # 1 = left -1 = right
        direction = 1 if angle > 0 else -1
        while self.experiment_supervisor.step(self.timestep) != -1:

            print("Max rotational motor velocity: ", self.max_motor_velocity)

            # Reads and Prints Robot's Encoder Readings
            print("Motor Encoder Readings: ", self.get_encoder_readings())

            # Reads and Prints Robot's Lidar Readings Relative to Robot's Position
            print("Lidar Front Reading", self.get_lidar_range_image()[180])
            print("Lidar Left Reading", self.get_lidar_range_image()[90])
            print("Lidar Rear Reading", self.get_lidar_range_image()[0])
            print("Lidar Right Reading", self.get_lidar_range_image()[270])
            print("Simulation Time", self.experiment_supervisor.getTime())

            # Sets the robot's motor velocity to 18 rad/sec
            self.set_left_motor_velocity(direction * speed * -1)
            self.set_right_motor_velocity(direction * speed)

            # Calculates distance the wheel has turned since beginning of simulation
            distance_left_wheel_traveled = self.wheel_radius * (self.get_left_motor_encoder_reading() - left_motor_initial_angle)
            distance_right_wheel_traveled = self.wheel_radius * (self.get_right_motor_encoder_reading() - right_motor_initial_angle)
            travel_time = self.experiment_supervisor.getTime() - time_initial

            wheel_distance_average = (direction * distance_left_wheel_traveled * -1 + direction * distance_right_wheel_traveled) / 2
            distance_goal = direction * (self.axel_length * math.pi * angle) / 360  # distance traveled by the wheel to turn desired angle.
            print("Compass Reading", self.get_compass_reading())
            print("Distance Goal", distance_goal)
            print("Travel Distance", wheel_distance_average)

            # Error region based on speed
            error_region = 0.09 * speed * self.wheel_radius
            # Stops the robot after the robot moves a distance of 1.5 meters
            if distance_goal + error_region > wheel_distance_average > distance_goal - error_region:
                print(f"Time to turn {angle} degrees:{travel_time:.2f}")
                self.stop()
                break

    # Turns the robot on a circle of a specified radius by a specified angle (in degrees) at a specified speed (in rad/sec)
    def turn_on_circle(self, angle, speed, radius):
        # 1 = left -1 = right
        direction = 1 if angle > 0 else -1
        w = speed / radius  # angular velocity of robot
        left_speed = w * (radius + direction * -1 * self.axel_length / 2)  # speed of left wheel
        right_speed = w * (radius + direction * self.axel_length / 2)  # speed of right wheel
        distance_goal = direction * radius * math.pi * angle / 180  # distance goal for robot

        # Caps the robots speed to max velocity, and leaves wiggle room for outer wheel to be faster
        if left_speed > self.max_motor_velocity:
            ratio = self.max_motor_velocity / left_speed
            left_speed *= ratio
            right_speed *= ratio
        if right_speed > self.max_motor_velocity:
            ratio = self.max_motor_velocity / right_speed
            left_speed *= ratio
            right_speed *= ratio
        
        # Records the initial time and encoder readings of the robot's wheels
        time_initial = self.experiment_supervisor.getTime()
        left_motor_initial_angle = self.get_left_motor_encoder_reading()
        right_motor_initial_angle = self.get_right_motor_encoder_reading()
        
        while self.experiment_supervisor.step(self.timestep) != -1:

            print("Max rotational motor velocity: ", self.max_motor_velocity)

            # Reads and Prints Robot's Encoder Readings
            print("Motor Encoder Readings: ", self.get_encoder_readings())

            # Reads and Prints Robot's Lidar Readings Relative to Robot's Position
            print("Lidar Front Reading", self.get_lidar_range_image()[180])
            print("Lidar Left Reading", self.get_lidar_range_image()[90])
            print("Lidar Rear Reading", self.get_lidar_range_image()[0])
            print("Lidar Right Reading", self.get_lidar_range_image()[270])
            print("Simulation Time", self.experiment_supervisor.getTime())

            # Sets the robot's motor velocity
            self.set_left_motor_velocity(left_speed)
            self.set_right_motor_velocity(right_speed)

            # Calculates distance the wheel has turned since beginning of simulation
            distance_left_wheel_traveled = self.wheel_radius * (self.get_left_motor_encoder_reading() - left_motor_initial_angle)
            distance_right_wheel_traveled = self.wheel_radius * (self.get_right_motor_encoder_reading() - right_motor_initial_angle)
            travel_time = self.experiment_supervisor.getTime() - time_initial

            wheel_distance_average = (distance_left_wheel_traveled + distance_right_wheel_traveled) / 2
            print("Compass Reading", self.get_compass_reading())
            print("Distance Goal", distance_goal)
            print("Travel Distance", wheel_distance_average)

            # Error region based on speed
            error_region = 0.08 * speed * self.wheel_radius
            # Stops the robot after the robot moves a distance of 1.5 meters
            if distance_goal + error_region > wheel_distance_average > distance_goal - error_region:
                print(f"Time to turn {angle} degrees:{travel_time:.2f}")
                self.stop()
                break

    # Helper function to calculate PID output
    def pid_calc(self, error, Kp = 20, Ki = 0, Kd = 0, I = 0, prev_error = 0, label = "PID"):
        P = Kp * error
        I = Ki * (I + error * self.timestep)
        D = Kd * (error - prev_error) / self.timestep
        prev_error = error
        phi = self.saturation(P + I + D)
        print(f"{label} - Error: {error:.4f}")
        print(f"{label} - P: {P:.4f}, I: {I:.4f}, D: {D:.4f}")
        print(f"{label} - PID output (phi): {phi:.4f}")
        return phi, I, prev_error

    # Moves the robot towards a specified distance using a PID controller based on the lidar reading
    def move_pid_lidar(self, distance = 1, Kp = 10.0, Ki = 0.1, Kd = 0.5, tolerance = 0.001):
        I = 0
        prev_error = 0
        while self.experiment_supervisor.step(self.timestep) != -1:
            error = self.get_lidar_range_image()[180] - distance

            print("\nMoving with PID Lidar:")
            print(f"Current Lidar Reading: {self.get_lidar_range_image()[180]:.4f}, Error: {error:.4f}")

            phi, I, prev_error = self.pid_calc(error, Kp, Ki, Kd, I, prev_error)

            self.set_left_motor_velocity(phi)
            self.set_right_motor_velocity(phi)
            if abs(error) < tolerance :
                self.stop()
                break

    # Moves the robot towards a specified distance using a PID controller based on the encoder reading
    def move_pid_encoder(self, distance = 1, Kp = 10.0, Ki = 0.1, Kd = 0.5, tolerance = 0.001):
        I = 0
        prev_error = 0
        angle_delta = 0
        initial = (self.get_left_motor_encoder_reading() + self.get_right_motor_encoder_reading()) / 2
        while self.experiment_supervisor.step(self.timestep) != -1:
            current = (self.get_left_motor_encoder_reading() + self.get_right_motor_encoder_reading()) / 2
            error = distance - (current - initial) * self.wheel_radius

            print("\nMoving with PID Encoder:")
            print(f"Moving {'forward' if error > 0 else 'backward'}")
            print(f"Traveled Distance: {(current - initial) * self.wheel_radius:.4f}, Error: {error:.4f}")

            phi, I, prev_error = self.pid_calc(error, Kp, Ki, Kd, I, prev_error)

            self.set_left_motor_velocity(phi)
            self.set_right_motor_velocity(phi)
            if abs(error) < tolerance :
                self.stop()
                break

    # Turns the robot to a specified angle using a PID controller based on the compass reading
    # (+degrees = counterclockwise, -degrees = clockwise)
    def turn_pid_compass(self, angle = 180, Kp = 10.0, Ki = 0.1, Kd = 0.5, tolerance = 0.001):
        I = 0
        prev_error = 0
        net_delta = 0
        prev_compass = self.get_compass_reading()
        while self.experiment_supervisor.step(self.timestep) != -1:
            delta = self.get_compass_reading() - prev_compass
            if delta > 180:
                delta -= 360
            elif delta < -180:
                delta += 360
            net_delta += delta
            prev_compass = self.get_compass_reading()
            error = angle - net_delta

            print("\nTurning PID Compass:")
            print(f"Turning {'counterclockwise' if angle > 0 else 'clockwise'}")
            print(f"Current net delta: {net_delta:.4f}, Error: {error:.4f}")

            # Recalibrates Kp/Ki/Kd to account for wheel distance traveled
            # for easy compatibility with other PID functions
            r = (math.pi / 180) * self.robot_radius # Distance per compass degree turned

            phi, I, prev_error = self.pid_calc(error, Kp * r, Ki * r, Kd * r, I, prev_error)

            print(f"Left wheel speed: {-1 * phi:.4f}, Right wheel speed: {phi:.4f}")

            self.set_left_motor_velocity(-1 * phi)
            self.set_right_motor_velocity(phi)
            if abs(error) < tolerance :
                self.stop()
                break

    # Robot moves to a goal and stops a specified distance away using a PID controller based on the lidar reading
    def find_goal(self, distance = 0.25, Kp = 0.2):
        landmarks = self.camera.getRecognitionObjects()
        if len(landmarks) >= 1:
            forward_distance = self.get_lidar_range_image()[180]
            forward_distance = forward_distance if not math.isinf(forward_distance) else 100
            error = forward_distance - distance
            phi = self.pid_calc(error, label = "Find Goal Forward")[0]
            goal = landmarks[0]
            goal_x = goal.getPositionOnImage()[0]
            midpoint = self.camera.getWidth() / 2

            error = goal_x - midpoint

            delta_left = self.pid_calc(error, Kp, label = "Find Goal Turning")[0]
            delta_right = -delta_left

            phi_left = phi + delta_left
            phi_right = phi + delta_right

        else:
            phi_left = -5
            phi_right = 5
        phi_left = self.saturation(phi_left)
        phi_right = self.saturation(phi_right)
        return phi_left, phi_right
  
    # Follows a wall on its left (side = 0) or right (side = 1) using a PID controller based on the lidar reading
    def wall_follow_pid(self, side = 0, Df = 0.2, Kpf = 10.0, Ds = 0.5, Kps = 5.5, Kds = 0.5, prev_error = 0):
        front_distance = min(self.get_lidar_range_image()[175:185])
        side_distance = min(self.get_lidar_range_image()[80 + 110*side:170 + 110*side])
        turn_amp = 0

        # Turns when approaching corners
        if front_distance < Ds + 0.05 or front_distance < side_distance:
            self.turn_pid_compass(45 if side == 1 else -45)
            front_distance = min(self.get_lidar_range_image()[175:185])
            side_distance = min(self.get_lidar_range_image()[80 + 110*side:170 + 110*side])
        

        front_distance = front_distance if not math.isinf(front_distance) else 100
        error = front_distance - Df
        phi = self.pid_calc(error, Kpf, label = "Wall Following Front")[0]

        side_distance = side_distance if not math.isinf(side_distance) else 100
        side_error = side_distance - Ds

        label = f"Wall Following Side {'Left' if side == 0 else 'Right'}"
        delta_phi_l = self.pid_calc(side_error, Kps, Kd = Kds, label = label)[0] * (1 if side == 1 else -1)
        delta_phi_r = -delta_phi_l

        phi_left = phi + delta_phi_l - turn_amp
        phi_right = phi + delta_phi_r + turn_amp
        phi_left = self.saturation(phi_left)
        phi_right = self.saturation(phi_right)

        return phi_left, phi_right, error

    def bug_0(self, state):
        if state == "MTG":
            if (len(self.camera.getRecognitionObjects()) == 0 and min(self.get_lidar_range_image()[100:260]) < 0.8):
                return "WF"
            elif (len(self.camera.getRecognitionObjects()) == 1 and min(self.get_lidar_range_image()[170:190]) < 0.27):
                return "Done"
            else:
                return "MTG"
        elif state == "WF":
            if len(self.camera.getRecognitionObjects()) > 0:
                return "MTG"
            else:
                return "WF"
        else:
            return "DONE"

    def to_rc(self, cell_id, width = 5):
        row = cell_id // width
        col = cell_id % width
        return row, col

    def to_cell(self, row, col, width = 5):
        return row * width + col

    def to_expanded(self, cell_id, width = 5):
        # Convert to rc if cell id given
        row, col = self.to_rc(cell_id, width)
        if col == -1:
            col = row % 5
            row = row // 5
        return row * 2 + 1, col * 2 + 1

    def build_wavefront_grid(self, map, width = 5, height = 5):
        grid = [[0 for _ in range(width * 2 + 1)] for _ in range(height * 2 + 1)]
        for cell_id, walls in map.items():
            row, col = self.to_expanded(cell_id, width)
            # Adds walls to the grid based on the provided map
            grid[row - 1][col] = walls[0]
            grid[row][col + 1] = walls[1]
            grid[row + 1][col] = walls[2]
            grid[row][col - 1] = walls[3]

            # Diagonals to cells will always be counted as walls in expanded map, so we can set them to 1
            grid[row - 1][col - 1] = 1
            grid[row - 1][col + 1] = 1
            grid[row + 1][col - 1] = 1
            grid[row + 1][col + 1] = 1
        return grid

    def print_wavefront_grid(self, grid):
        for row in grid:
            print(" ".join("## " if cell == 1 else "   " if cell == 0 else str(cell).zfill(2) + ' ' for cell in row))

    def wavefront_fill(self,grid, goal_rc):
        gr, gc = goal_rc

        grid[gr][gc] = 2  # Set the goal cell to 2

        Q = deque()
        Q.append((gr, gc))

        # Valid moves, North, East, South, West
        moves = (-1, 0), (0, 1), (1, 0), (0, -1)

        while Q:
            # Pop next cell from queue
            r, c = Q.popleft()
            # Evaluates all valid moves
            for dr, dc in moves:
                # Calulate new row and column from the move
                nr, nc = r + dr, c + dc
                # If new cell is in grid and empty
                if 0 <= nr < len(grid) and 0 <= nc < len(grid[0]) and grid[nr][nc] == 0:
                    # Fill new cell with value of current cell + 1
                    grid[nr][nc] = grid[r][c] + 1
                    # Add new cell to queue for further evaluation
                    Q.append((nr, nc))
    
    def expanded_path(self, grid, start_rc, goal_rc):
        sr, sc = start_rc
        gr, gc = goal_rc

        path = []
        current_cell = (sr, sc)

        # Valid moves, North, East, South, West
        moves = (-1, 0), (0, 1), (1, 0), (0, -1)

        # Trace wavefront values from start to goal
        while current_cell != (gr, gc):
            r, c = current_cell
            path.append(current_cell)
            # Find the neighbor one step closer to goal
            for dr, dc in moves:
                nr, nc = r + dr, c + dc
                if 0 <= nr < len(grid) and 0 <= nc < len(grid[0]) and grid[nr][nc] == grid[r][c] - 1:
                    next_cell = (nr, nc)
                    break
            if next_cell is None or grid[next_cell[0]][next_cell[1]] >= grid[r][c]:
                print("Goal not reachable from start cell.")
                break  # No valid next cell or no progress can be made
            current_cell = next_cell

        path.append((gr, gc))  # Add the goal cell to the path
        return path

    def expanded_path_to_cells(self, path):
        cell_ids = []
        i = 0
        for r, c in path:
            if i % 2 == 0:  # Only convert every other cell in the expanded path to cell IDs
                cell_id = ((r - 1) // 2, (c - 1) // 2)
                cell_ids.append(cell_id)
            i += 1
        return cell_ids

    def follow_path(self, path_rcs):
        previous_cell = None
        for cell in path_rcs:
            next_cell = cell
            if previous_cell is None:
                previous_cell = next_cell
                continue

            compass = self.get_compass_reading()
                        
            # Determine the direction to turn based on the relative position of the next cell
            if next_cell[0] > previous_cell[0]:  # Move down
                delta = -90 - compass
            elif next_cell[0] < previous_cell[0]:  # Move up
                delta = 90 - compass
            elif next_cell[1] > previous_cell[1]:  # Move right
                delta = 0 - compass
            elif next_cell[1] < previous_cell[1]:  # Move left
                delta = 180 - compass

            # Normalize delta to be within [-180, 180]
            if delta > 180:
                delta -= 360
            elif delta < -180:
                delta += 360

            # Turn the robot to face the next cell
            self.turn_pid_compass(delta)
            
            # Move straight to the next cell
            self.move_pid_encoder(1)  # Assuming each cell is 0.5 meters apart
            previous_cell = next_cell