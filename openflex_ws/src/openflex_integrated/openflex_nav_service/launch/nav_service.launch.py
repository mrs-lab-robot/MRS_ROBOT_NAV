#!/usr/bin/env python3
"""Start the OpenFlex named-place navigation task service."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default_socket = os.path.join(
        os.path.expanduser("~"), "openflex_all", ".runtime", "nav-service.sock")
    share_dir = get_package_share_directory("openflex_nav_service")
    places_yaml = os.path.join(share_dir, "config", "places.yaml")
    default_places = (
        places_yaml if os.path.isfile(places_yaml)
        else os.path.join(share_dir, "config", "places.example.yaml"))
    return LaunchDescription([
        DeclareLaunchArgument(
            "socket_path", default_value=default_socket,
            description="Private Unix socket used by the voice application"),
        DeclareLaunchArgument(
            "places_file", default_value=default_places,
            description="YAML file with named navigation targets"),
        DeclareLaunchArgument(
            "map_frame", default_value="map",
            description="Nav2 map frame"),
        DeclareLaunchArgument(
            "max_nav_secs", default_value="300.0",
            description="Cancel a navigation task after this many seconds"),
        Node(
            package="openflex_nav_service",
            executable="nav_service",
            name="openflex_nav_service",
            output="screen",
            parameters=[{
                "socket_path": LaunchConfiguration("socket_path"),
                "places_file": LaunchConfiguration("places_file"),
                "map_frame": LaunchConfiguration("map_frame"),
                "max_nav_secs": LaunchConfiguration("max_nav_secs"),
            }],
        ),
    ])
