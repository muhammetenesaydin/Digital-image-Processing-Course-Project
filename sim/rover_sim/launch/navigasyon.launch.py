import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    rover_sim_dir = os.environ.get("ROVER_SIM_DIR", os.path.expanduser("~/rover_sim"))
    default_wp = os.path.join(rover_sim_dir, "config", "aracparkur1_waypoints.csv")

    return LaunchDescription([
        DeclareLaunchArgument(
            "waypoint_file",
            default_value=default_wp,
            description="Takip edilecek CSV waypoint dosyasının tam yolu."
        ),
        DeclareLaunchArgument(
            "loop",
            default_value="true",
            description="Parkur bittiğinde tekrar baştan başlasın mı?"
        ),
        DeclareLaunchArgument(
            "max_speed_pwm",
            default_value="1750",
            description="Maksimum gaz PWM değeri (1500=dur, 2000=maks)."
        ),
        DeclareLaunchArgument(
            "acceptance_radius",
            default_value="1.5",
            description="Hedefe ulaşıldı sayılma kabul yarıçapı (metre)."
        ),
        Node(
            package="rover_sim",
            executable="rover_nav.py",
            name="rover_navigator",
            output="screen",
            parameters=[{
                "waypoint_file": LaunchConfiguration("waypoint_file"),
                "loop_waypoints": LaunchConfiguration("loop"),
                "max_speed_pwm": LaunchConfiguration("max_speed_pwm"),
                "acceptance_radius": LaunchConfiguration("acceptance_radius"),
            }]
        )
    ])

