import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from geometry_msgs.msg import Point
import json
import heapq

MAZE_SIZE = 16  # 16x16 standard micromouse maze

class FloodFillSolver(Node):
    def __init__(self):
        super().__init__('flood_fill_solver')

        # Internal maze representation
        # walls[r][c] = {'N': bool, 'S': bool, 'E': bool, 'W': bool}
        self.walls = self._init_walls()
        self.visited = [[False] * MAZE_SIZE for _ in range(MAZE_SIZE)]
        self.flood_values = [[0] * MAZE_SIZE for _ in range(MAZE_SIZE)]
        self.robot_pos = (0, 0)   # Start: bottom-left
        self.robot_dir = 'N'       # Facing north initially

        # Center cells (goal)
        self.goal_cells = {(7, 7), (7, 8), (8, 7), (8, 8)}

        # Publishers & Subscribers
        self.map_pub = self.create_publisher(String, '/maze_map', 10)
        self.path_pub = self.create_publisher(String, '/planned_path', 10)
        self.wall_sub = self.create_subscription(
            String, '/detected_walls', self.wall_callback, 10)
        self.pos_sub = self.create_subscription(
            String, '/robot_cell', self.position_callback, 10)

        # Run flood fill initialization
        self._flood_fill_to_goal()

        self.get_logger().info('FloodFillSolver initialized. Goal: center cells.')
        timer_period = 0.5
        self.timer = self.create_timer(timer_period, self.publish_map)

    def _init_walls(self):
        walls = []
        for r in range(MAZE_SIZE):
            row = []
            for c in range(MAZE_SIZE):
                # Outer boundary walls
                row.append({
                    'N': (r == MAZE_SIZE - 1),
                    'S': (r == 0),
                    'E': (c == MAZE_SIZE - 1),
                    'W': (c == 0)
                })
            walls.append(row)
        return walls

    def _flood_fill_to_goal(self):
        """Classic flood fill: assigns distance values from goal to all cells."""
        INF = 9999
        for r in range(MAZE_SIZE):
            for c in range(MAZE_SIZE):
                self.flood_values[r][c] = INF

        queue = []
        for (gr, gc) in self.goal_cells:
            self.flood_values[gr][gc] = 0
            heapq.heappush(queue, (0, gr, gc))

        while queue:
            dist, r, c = heapq.heappop(queue)
            if dist > self.flood_values[r][c]:
                continue
            for dr, dc, direction in [(-1,0,'S'),(1,0,'N'),(0,-1,'W'),(0,1,'E')]:
                nr, nc = r + dr, c + dc
                if 0 <= nr < MAZE_SIZE and 0 <= nc < MAZE_SIZE:
                    if not self.walls[r][c][direction]:
                        new_dist = dist + 1
                        if new_dist < self.flood_values[nr][nc]:
                            self.flood_values[nr][nc] = new_dist
                            heapq.heappush(queue, (new_dist, nr, nc))

    def get_next_move(self, row, col):
        """Returns the best direction to move from current cell."""
        current_val = self.flood_values[row][col]
        best_dir = None
        best_val = current_val

        moves = [('N', 1, 0), ('S', -1, 0), ('E', 0, 1), ('W', 0, -1)]
        for direction, dr, dc in moves:
            nr, nc = row + dr, col + dc
            if 0 <= nr < MAZE_SIZE and 0 <= nc < MAZE_SIZE:
                if not self.walls[row][col][direction]:
                    if self.flood_values[nr][nc] < best_val:
                        best_val = self.flood_values[nr][nc]
                        best_dir = direction
        return best_dir

    def wall_callback(self, msg):
        """Updates internal map when new walls are detected."""
        try:
            data = json.loads(msg.data)
            r, c = data['row'], data['col']
            for d in ['N', 'S', 'E', 'W']:
                if d in data:
                    self.walls[r][c][d] = data[d]
                    # Mirror on neighbor
                    mirror = {'N': (1,0,'S'), 'S': (-1,0,'N'), 'E': (0,1,'W'), 'W': (0,-1,'E')}
                    dr, dc, opp = mirror[d]
                    nr, nc = r + dr, c + dc
                    if 0 <= nr < MAZE_SIZE and 0 <= nc < MAZE_SIZE:
                        self.walls[nr][nc][opp] = data[d]
            # Re-flood after wall update
            self._flood_fill_to_goal()
        except Exception as e:
            self.get_logger().warn(f'Wall update error: {e}')

    def position_callback(self, msg):
        """Updates robot position and publishes next move."""
        try:
            data = json.loads(msg.data)
            r, c = data['row'], data['col']
            self.robot_pos = (r, c)
            self.visited[r][c] = True
            next_dir = self.get_next_move(r, c)
            if next_dir:
                move_msg = String()
                move_msg.data = json.dumps({'move': next_dir, 'row': r, 'col': c})
                self.path_pub.publish(move_msg)
        except Exception as e:
            self.get_logger().warn(f'Position update error: {e}')

    def publish_map(self):
        """Serializes the flood values map and publishes it."""
        map_data = {
            'flood_values': self.flood_values,
            'visited': self.visited,
            'robot_pos': list(self.robot_pos),
            'robot_dir': self.robot_dir,
        }
        msg = String()
        msg.data = json.dumps(map_data)
        self.map_pub.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = FloodFillSolver()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()