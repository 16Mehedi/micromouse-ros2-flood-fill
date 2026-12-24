import rclpy
from rclpy.node import Node
from visualization_msgs.msg import Marker, MarkerArray
from std_msgs.msg import String, ColorRGBA
from geometry_msgs.msg import Point
import json

CELL_SIZE = 0.18

class MazeVisualizer(Node):
    def __init__(self):
        super().__init__('maze_visualizer')
        self.marker_pub = self.create_publisher(MarkerArray, '/maze_markers', 10)
        self.map_sub = self.create_subscription(
            String, '/maze_map', self.map_callback, 10)
        self.get_logger().info('MazeVisualizer ready')

    def map_callback(self, msg):
        try:
            data = json.loads(msg.data)
            flood = data['flood_values']
            visited = data['visited']
            robot_pos = data['robot_pos']
        except Exception as e:
            self.get_logger().warn(f'Map parse error: {e}')
            return

        markers = MarkerArray()
        idx = 0

        for r in range(16):
            for c in range(16):
                m = Marker()
                m.header.frame_id = 'map'
                m.id = idx
                idx += 1
                m.type = Marker.CUBE
                m.action = Marker.ADD
                m.pose.position.x = c * CELL_SIZE + CELL_SIZE / 2
                m.pose.position.y = r * CELL_SIZE + CELL_SIZE / 2
                m.pose.position.z = 0.005
                m.scale.x = CELL_SIZE * 0.9
                m.scale.y = CELL_SIZE * 0.9
                m.scale.z = 0.01
                m.pose.orientation.w = 1.0

                if [r, c] == robot_pos:
                    # Robot cell: bright green
                    m.color = ColorRGBA(r=0.0, g=1.0, b=0.0, a=0.9)
                elif visited[r][c]:
                    # Visited: blue gradient by flood value
                    fv = flood[r][c]
                    norm = min(fv / 112.0, 1.0)
                    m.color = ColorRGBA(r=norm * 0.3, g=0.6 - norm * 0.4, b=1.0 - norm * 0.5, a=0.5)
                else:
                    # Unvisited: faint gray
                    m.color = ColorRGBA(r=0.3, g=0.3, b=0.3, a=0.15)

                markers.markers.append(m)

        self.marker_pub.publish(markers)

def main(args=None):
    rclpy.init(args=args)
    node = MazeVisualizer()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()