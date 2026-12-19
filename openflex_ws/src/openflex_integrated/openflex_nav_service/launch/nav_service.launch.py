#!/usr/bin/env python3
"""Start the OpenFlex named-place navigation task service."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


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
        DeclareLaunchArgument(
            "require_scan_verification", default_value="true",
            description="Verify operator initial pose against scan and map"),
        DeclareLaunchArgument(
            "scan_match_min_clearance", default_value="0.20",
            description="Minimum distance from robot centre to mapped obstacles."),
        DeclareLaunchArgument(
            "scan_match_min_score", default_value="0.70",
            description="Minimum scan-to-map match ratio for localization"),
        DeclareLaunchArgument(
            "scan_match_manual_min_score", default_value="0.55",
            description="Lower verification threshold for an operator /relocalize prior."),
        DeclareLaunchArgument(
            "relocalize_verify_timeout", default_value="20.0",
            description="Seconds to wait for localization verification"),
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
                "require_scan_verification": ParameterValue(
                    LaunchConfiguration("require_scan_verification"), value_type=bool),
                "scan_match_min_score": ParameterValue(
                    LaunchConfiguration("scan_match_min_score"), value_type=float),
                "scan_match_manual_min_score": ParameterValue(
                    LaunchConfiguration("scan_match_manual_min_score"), value_type=float),
                "scan_match_min_clearance": ParameterValue(
                    LaunchConfiguration("scan_match_min_clearance"), value_type=float),
                "relocalize_verify_timeout": ParameterValue(
                    LaunchConfiguration("relocalize_verify_timeout"), value_type=float),
            }],
        ),
    ])
