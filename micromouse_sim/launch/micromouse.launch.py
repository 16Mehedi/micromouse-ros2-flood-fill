import os
from launch import LaunchDescription
from launch.actions import ExecuteProcess, TimerAction
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import xacro
os.environ["GAZEBO_MASTER_URI"] = "http://localhost:11346"

def generate_launch_description():
    pkg = get_package_share_directory("micromouse_sim")
    urdf_path = os.path.join(pkg, "urdf", "micromouse.urdf.xacro")
    world_path = os.path.join(pkg, "worlds", "maze_world.sdf")
    robot_description = xacro.process_file(urdf_path).toxml()
    gzserver = ExecuteProcess(cmd=["gzserver","--verbose",world_path,"-s","libgazebo_ros_init.so","-s","libgazebo_ros_factory.so"],output="screen")
    gzclient = TimerAction(period=3.0,actions=[ExecuteProcess(cmd=["gzclient","--verbose"],output="screen")])
    rsp = Node(package="robot_state_publisher",executable="robot_state_publisher",parameters=[{"robot_description":robot_description,"use_sim_time":True}],output="screen")
    spawn = TimerAction(period=5.0,actions=[Node(package="gazebo_ros",executable="spawn_entity.py",arguments=["-topic","robot_description","-entity","micromouse","-x","0.09","-y","0.09","-z","0.01","-Y","0.0"],output="screen")])
    flood_fill = TimerAction(period=8.0,actions=[Node(package="micromouse_sim",executable="flood_fill_solver",output="screen")])
    controller = TimerAction(period=8.0,actions=[Node(package="micromouse_sim",executable="mouse_controller",output="screen")])
    visualizer = TimerAction(period=8.0,actions=[Node(package="micromouse_sim",executable="maze_visualizer",output="screen")])
    static_tf = Node(package="tf2_ros",executable="static_transform_publisher",arguments=["--x","0","--y","0","--z","0","--roll","0","--pitch","0","--yaw","0","--frame-id","map","--child-frame-id","odom"],output="screen")
    rviz = TimerAction(period=4.0,actions=[Node(package="rviz2",executable="rviz2",arguments=["-d",os.path.join(pkg,"config","rviz_config.rviz")],output="screen")])
    return LaunchDescription([gzserver,gzclient,rsp,spawn,static_tf,flood_fill,controller,visualizer,rviz])
