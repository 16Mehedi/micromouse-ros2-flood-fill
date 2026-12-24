import rclpy
from rclpy.node import Node
from visualization_msgs.msg import Marker, MarkerArray
from std_msgs.msg import String, ColorRGBA
from geometry_msgs.msg import Point
import json

CELL_SIZE = 0.18
MAZE_SIZE = 16
GOAL_CELLS = [(7,7),(7,8),(8,7),(8,8)]

class MazeVisualizer(Node):
    def __init__(self):
        super().__init__('maze_visualizer')
        self.marker_pub = self.create_publisher(MarkerArray, '/maze_markers', 10)
        self.map_sub = self.create_subscription(
            String, '/maze_map', self.map_callback, 10)
        # Publish static goal markers on a timer even before map arrives
        self.timer = self.create_timer(1.0, self.publish_goal_markers)
        self.latest_map = None
        self.get_logger().info('MazeVisualizer ready')

    def publish_goal_markers(self):
        markers = MarkerArray()
        # Delete all old markers first
        delete_all = Marker()
        delete_all.action = Marker.DELETEALL
        markers.markers.append(delete_all)

        idx = 1
        # Draw flood value cells if map available
        if self.latest_map:
            flood = self.latest_map['flood_values']
            visited = self.latest_map['visited']
            robot_pos = self.latest_map['robot_pos']
            for r in range(MAZE_SIZE):
                for c in range(MAZE_SIZE):
                    m = Marker()
                    m.header.frame_id = 'map'
                    m.header.stamp = self.get_clock().now().to_msg()
                    m.id = idx
                    idx += 1
                    m.type = Marker.CUBE
                    m.action = Marker.ADD
                    m.pose.position.x = c * CELL_SIZE + CELL_SIZE / 2
                    m.pose.position.y = r * CELL_SIZE + CELL_SIZE / 2
                    m.pose.position.z = 0.001
                    m.scale.x = CELL_SIZE * 0.85
                    m.scale.y = CELL_SIZE * 0.85
                    m.scale.z = 0.002
                    m.pose.orientation.w = 1.0
                    if [r, c] == robot_pos:
                        m.color = ColorRGBA(r=0.0, g=1.0, b=0.0, a=0.9)
                    elif visited[r][c]:
                        fv = flood[r][c]
                        norm = min(fv / 28.0, 1.0)
                        m.color = ColorRGBA(r=0.0, g=0.4+norm*0.3, b=1.0-norm*0.6, a=0.55)
                    else:
                        m.color = ColorRGBA(r=0.15, g=0.15, b=0.15, a=0.12)
                    markers.markers.append(m)

        # Always draw goal markers (bright red, tall pillars)
        for (gr, gc) in GOAL_CELLS:
            m = Marker()
            m.header.frame_id = 'map'
            m.header.stamp = self.get_clock().now().to_msg()
            m.id = idx
            idx += 1
            m.type = Marker.CYLINDER
            m.action = Marker.ADD
            m.pose.position.x = gc * CELL_SIZE + CELL_SIZE / 2
            m.pose.position.y = gr * CELL_SIZE + CELL_SIZE / 2
            m.pose.position.z = 0.06
            m.scale.x = CELL_SIZE * 0.7
            m.scale.y = CELL_SIZE * 0.7
            m.scale.z = 0.12
            m.pose.orientation.w = 1.0
            m.color = ColorRGBA(r=1.0, g=0.1, b=0.1, a=0.85)
            markers.markers.append(m)

        # Goal text label
        txt = Marker()
        txt.header.frame_id = 'map'
        txt.header.stamp = self.get_clock().now().to_msg()
        txt.id = idx
        idx += 1
        txt.type = Marker.TEXT_VIEW_FACING
        txt.action = Marker.ADD
        txt.pose.position.x = 7.5 * CELL_SIZE
        txt.pose.position.y = 7.5 * CELL_SIZE
        txt.pose.position.z = 0.25
        txt.scale.z = 0.08
        txt.pose.orientation.w = 1.0
        txt.text = "GOAL"
        txt.color = ColorRGBA(r=1.0, g=1.0, b=0.0, a=1.0)
        markers.markers.append(txt)

        self.marker_pub.publish(markers)

    def map_callback(self, msg):
        try:
            self.latest_map = json.loads(msg.data)
        except Exception as e:
            self.get_logger().warn(f'Map parse error: {e}')

def main(args=None):
    rclpy.init(args=args)
    node = MazeVisualizer()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
