"""
TEKNOFEST 2026 - Sürü İHA Yarışması
Launch file: Pitch / Roll Manoeuvre Mission

Spawns:
  - Micro XRCE-DDS Agent (UDP port 8888)
  - QGroundControl
  - 3 x PX4 SITL (gz_x500) with randomised initial positions
  - pitch_roll_mission ROS2 node (delayed 25s for sim to settle)

Usage:
  ros2 launch drone_control pitch_roll_mission.launch.py
"""

import os
import random
from launch import LaunchDescription
from launch.actions import ExecuteProcess, TimerAction
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    ld = LaunchDescription()

    # ------------------------------------------------------------------
    # Generate random starting positions for drones 2 and 3
    # (same logic as existing swarm_drone.py)
    # ------------------------------------------------------------------
    occupied = [(0, 0)]
    min_dist = 2.0
    drone_poses = []

    for _ in range(2):
        while True:
            rx = random.randint(-5, 5)
            ry = random.randint(-5, 5)
            conflict = any(
                ((rx - ox) ** 2 + (ry - oy) ** 2) ** 0.5 < min_dist
                for ox, oy in occupied
            )
            if not conflict:
                occupied.append((rx, ry))
                drone_poses.append(f"{rx},{ry}")
                break

    # ------------------------------------------------------------------
    # Paths  (same as existing project — user-home-relative)
    # ------------------------------------------------------------------
    home_dir = os.path.expanduser('~')
    px4_dir = os.path.join(home_dir, 'PX4-Autopilot')
    micro_xrce_dir = os.path.join(home_dir, 'Micro-XRCE-DDS-Agent')
    qgc_dir = os.path.join(home_dir, 'QGC')

    # ------------------------------------------------------------------
    # 1. Micro XRCE-DDS Agent
    # ------------------------------------------------------------------
    ld.add_action(
        ExecuteProcess(
            cmd=['MicroXRCEAgent udp4 -p 8888'],
            shell=True,
            cwd=micro_xrce_dir,
            output='screen',
        )
    )

    # ------------------------------------------------------------------
    # 2. QGroundControl
    # ------------------------------------------------------------------
   # ld.add_action(
    #    ExecuteProcess(
     #       cmd=['./QGroundControl.AppImage'],
      #      shell=True,
       #     cwd=qgc_dir,
        #    output='screen',
     #   )
   # )

    # ------------------------------------------------------------------
    # 3. Drone 1 — spawned with Gazebo  (sys_id=1, default namespace)
    # ------------------------------------------------------------------
    ld.add_action(
        ExecuteProcess(
            cmd=['make', 'px4_sitl', 'gz_x500'],
            cwd=px4_dir,
            output='screen',
        )
    )

    # ------------------------------------------------------------------
    # 4. Drone 2  (sys_id=2, PX4 instance 1, topic prefix /px4_1/)
    # ------------------------------------------------------------------
    cmd_drone2 = (
        f"PX4_SYS_AUTOSTART=4001 "
        f"PX4_SIM_MODEL=gz_x500 "
        f"PX4_GZ_MODEL_POSE='{drone_poses[0]}' "
        f"./build/px4_sitl_default/bin/px4 -i 1"
    )
    ld.add_action(
        TimerAction(
            period=3.0,
            actions=[
                ExecuteProcess(
                    cmd=[cmd_drone2],
                    shell=True,
                    cwd=px4_dir,
                    output='screen',
                )
            ],
        )
    )

    # ------------------------------------------------------------------
    # 5. Drone 3  (sys_id=3, PX4 instance 2, topic prefix /px4_2/)
    # ------------------------------------------------------------------
    cmd_drone3 = (
        f"PX4_SYS_AUTOSTART=4001 "
        f"PX4_SIM_MODEL=gz_x500 "
        f"PX4_GZ_MODEL_POSE='{drone_poses[1]}' "
        f"./build/px4_sitl_default/bin/px4 -i 2"
    )
    ld.add_action(
        TimerAction(
            period=3.0,
            actions=[
                ExecuteProcess(
                    cmd=[cmd_drone3],
                    shell=True,
                    cwd=px4_dir,
                    output='screen',
                )
            ],
        )
    )

    # ------------------------------------------------------------------
    # 6. Pitch/Roll mission node  (delayed 25s — same as existing project)
    # ------------------------------------------------------------------
    ld.add_action(
        TimerAction(
            period=25.0,
            actions=[
                Node(
                    package='drone_control',
                    executable='pitch_roll_mission',
                    name='pitch_roll_mission',
                    output='screen',
                )
            ],
        )
    )

    return ld
