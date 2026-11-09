"""Single state publisher and bridge, no competing slider/mock publishers."""
from pathlib import Path
import os
import json
import numpy as np
import xml.etree.ElementTree as ET
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument,ExecuteProcess,RegisterEventHandler,EmitEvent,OpaqueFunction
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def setup(context):
    here=Path(__file__).resolve().parent
    config_path=LaunchConfiguration('config').perform(context)
    config=json.loads(Path(config_path).read_text())
    root=ET.parse(here/'model/urdf/dual_m1013_grippers.urdf').getroot()
    import sys
    if str(here) not in sys.path:sys.path.insert(0,str(here))
    from kinematics import validate_transform
    for prefix,placement in config.get('base_placements',{}).items():
        if prefix not in ('right','left'):raise ValueError('Invalid base prefix')
        t=validate_transform(placement['world_from_base'])
        if placement.get('verified') and not placement.get('source'):raise ValueError('Base placement source is required')
        pitch=np.arctan2(-t[2,0],np.hypot(t[0,0],t[1,0]))
        if abs(np.cos(pitch))>1e-7:roll,yaw=np.arctan2(t[2,1],t[2,2]),np.arctan2(t[1,0],t[0,0])
        else:roll,yaw=np.arctan2(-t[1,2],t[1,1]),0.
        joint=root.find(f"joint[@name='{prefix}_world_to_{prefix}_arm_base']")
        joint.find('origin').set('xyz',' '.join(map(str,t[:3,3])))
        joint.find('origin').set('rpy',' '.join(map(str,[roll,pitch,yaw])))
    # Relocate mesh paths at launch; delivered folder can move within this project.
    for mesh in root.findall('.//mesh'):
        suffix=mesh.get('filename').split('/meshes/')[-1]
        mesh.set('filename',(here/'model/meshes'/suffix).as_uri())
    description=ET.tostring(root,encoding='unicode')
    bridge=ExecuteProcess(cmd=['python',str(here/'bridge.py'),'--config',LaunchConfiguration('config'),
                               '--port',LaunchConfiguration('rpc_port'),
                               '--capture-path',LaunchConfiguration('capture_path')],output='screen')
    return [
        RegisterEventHandler(OnProcessExit(target_action=bridge,on_exit=[EmitEvent(event=Shutdown(reason='ROS bridge exited'))])),
        Node(package='robot_state_publisher',executable='robot_state_publisher',namespace='cad_arm',
            parameters=[{'robot_description':description,'frame_prefix':'cad_arm/','publish_frequency':50.0}],output='screen'),
        bridge,
        Node(package='rviz2',executable='rviz2',arguments=['-d',str(here/'config/integration.rviz')],
            condition=IfCondition(LaunchConfiguration('rviz')),output='screen'),
    ]


def generate_launch_description():
    here=Path(__file__).resolve().parent
    return LaunchDescription([
        DeclareLaunchArgument('config',default_value=str(here/'config/integration.json')),
        DeclareLaunchArgument('rviz',default_value='true'),
        DeclareLaunchArgument('rpc_port',default_value='18764'),
        DeclareLaunchArgument('capture_path',default_value=str(here/'runtime/capture.bin')),
        OpaqueFunction(function=setup),
    ])
