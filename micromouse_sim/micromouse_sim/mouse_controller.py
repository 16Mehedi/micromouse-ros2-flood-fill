import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from std_msgs.msg import String
import json, math

CELL = 0.18
MAZE = 16
LASER_X = 0.04      # laser is mounted 4 cm in front of the robot centre
LINEAR_SPD = 0.5
ANGULAR_SPD = 6.0
YAW_TOL = 0.05
DIST_TOL = 0.01
MOVE_TIMEOUT = 300  # control ticks (15 s)

GOALS = {(7, 7), (7, 8), (8, 7), (8, 8)}
DIR_YAW = {"N": math.pi/2, "S": -math.pi/2, "E": 0.0, "W": math.pi}
STEP = {"N": (1, 0), "S": (-1, 0), "E": (0, 1), "W": (0, -1)}  # (row, col)


def clamp(v, lim):
    return max(-lim, min(lim, v))


class MouseController(Node):
    """SENSE walls -> WAIT for solver -> TURN -> DRIVE one cell -> repeat."""

    def __init__(self):
        super().__init__("mouse_controller")
        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.wall_pub = self.create_publisher(String, "/detected_walls", 10)
        self.cell_pub = self.create_publisher(String, "/robot_cell", 10)
        self.create_subscription(LaserScan, "/scan", self.scan_cb, 10)
        self.create_subscription(Odometry, "/odom", self.odom_cb, 10)
        self.create_subscription(String, "/planned_path", self.move_cb, 10)
        self.x = self.y = self.yaw = None
        self.scan = None
        self.cell = (0, 0)
        self.moves = 0
        self.set_state("SENSE")
        self.create_timer(0.05, self.control_loop)
        self.get_logger().info("MouseController started")

    def set_state(self, state):
        self.state = state
        self.ticks = 0

    def odom_cb(self, msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        self.x, self.y = p.x, p.y
        self.yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))

    def scan_cb(self, msg):
        self.scan = msg

    def find_cell(self):
        col = max(0, min(MAZE-1, int(self.x / CELL)))
        row = max(0, min(MAZE-1, int(self.y / CELL)))
        return (row, col)

    def sense_walls(self):
        """Turn laser hits into world positions, so heading does not matter."""
        r, c = self.cell
        cx, cy = (c+0.5)*CELL, (r+0.5)*CELL
        lx = self.x + LASER_X*math.cos(self.yaw)
        ly = self.y + LASER_X*math.sin(self.yaw)
        hits = {"N": 0, "S": 0, "E": 0, "W": 0}
        s = self.scan
        for i, d in enumerate(s.ranges):
            if not s.range_min < d < s.range_max:
                continue
            a = self.yaw + s.angle_min + i*s.angle_increment
            dx = lx + d*math.cos(a) - cx
            dy = ly + d*math.sin(a) - cy
            if abs(dx) < 0.05 and 0.06 < abs(dy) < 0.12:
                hits["N" if dy > 0 else "S"] += 1
            elif abs(dy) < 0.05 and 0.06 < abs(dx) < 0.12:
                hits["E" if dx > 0 else "W"] += 1
        return {k: n >= 5 for k, n in hits.items()}

    def publish(self, pub, data):
        m = String()
        m.data = json.dumps(data)
        pub.publish(m)

    def move_cb(self, msg):
        d = json.loads(msg.data)
        if self.state != "WAIT" or (d["row"], d["col"]) != self.cell:
            return
        dr, dc = STEP[d["move"]]
        self.dest = (self.cell[0]+dr, self.cell[1]+dc)
        self.target_yaw = DIR_YAW[d["move"]]
        self.tx = (self.dest[1]+0.5)*CELL
        self.ty = (self.dest[0]+0.5)*CELL
        self.moves += 1
        self.get_logger().info(
            f"Move {self.moves} {d['move']}: {self.cell}->{self.dest}")
        self.set_state("TURN")

    def yaw_err(self):
        e = self.target_yaw - self.yaw
        return math.atan2(math.sin(e), math.cos(e))

    def control_loop(self):
        t = Twist()
        if self.x is None or self.scan is None:
            return
        self.ticks += 1
        if self.state == "SENSE":
            # stand still, send walls first, then ask the solver for a move
            if self.ticks == 2:
                self.cell = self.find_cell()
                walls = self.sense_walls()
                r, c = self.cell
                self.publish(self.wall_pub, {"row": r, "col": c, **walls})
            elif self.ticks >= 4:
                r, c = self.cell
                if self.cell in GOALS:
                    self.get_logger().info(
                        f"GOAL REACHED at {self.cell} after {self.moves} moves")
                    self.set_state("DONE")
                else:
                    self.set_state("WAIT")
                self.publish(self.cell_pub, {"row": r, "col": c})
        elif self.state == "WAIT":
            if self.ticks > 20:
                self.set_state("SENSE")
        elif self.state == "TURN":
            e = self.yaw_err()
            if abs(e) < YAW_TOL:
                self.set_state("DRIVE")
            else:
                t.angular.z = math.copysign(
                    max(0.4, min(ANGULAR_SPD, 4.0*abs(e))), e)
        elif self.state == "DRIVE":
            ch, sh = math.cos(self.target_yaw), math.sin(self.target_yaw)
            dx, dy = self.tx-self.x, self.ty-self.y
            ahead = dx*ch + dy*sh
            side = -dx*sh + dy*ch
            if ahead < DIST_TOL:
                self.set_state("SENSE")
            else:
                e = self.yaw_err() + clamp(6.0*side, 0.4)
                t.linear.x = max(0.05, min(LINEAR_SPD, 5.0*ahead))
                t.angular.z = clamp(4.0*e, 2.0)
        if self.state in ("TURN", "DRIVE") and self.ticks > MOVE_TIMEOUT:
            self.get_logger().warn("Move timed out, checking position again")
            self.set_state("SENSE")
        self.cmd_pub.publish(t)


def main(args=None):
    rclpy.init(args=args)
    node = MouseController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
