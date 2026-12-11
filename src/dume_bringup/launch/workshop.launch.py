"""Ubuntu 24.04 / Jazzy simulation entry point."""
import os
from pathlib import Path
import yaml
import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, IncludeLaunchDescription,
                            OpaqueFunction, RegisterEventHandler, SetEnvironmentVariable)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def share(pkg):
    return Path(get_package_share_directory(pkg))

def startup(context):
    def arg(key): return LaunchConfiguration(key).perform(context)
    def enabled(key): return arg(key).lower()=='true'
    def node(pkg,exe,**kwargs):
        params=kwargs.pop('parameters',[])
        return Node(package=pkg,executable=exe,output='screen',parameters=[{'use_sim_time':True},*params],**kwargs)
    desc=share('dume_description')
    sim=share('dume_simulation')
    planning=share('dume_motion_planning')/'config'
    xml=xacro.process_file(str(desc/'urdf/dume.urdf.xacro')).toxml()
    description={'robot_description':xml}
    def load(name): return yaml.safe_load((planning/name).read_text())
    move_params={**description,'robot_description_semantic':(planning/'dume.srdf').read_text(),
        'robot_description_kinematics':load('kinematics.yaml'),'robot_description_planning':load('joint_limits.yaml'),
        'planning_pipelines':['ompl'],'default_planning_pipeline':'ompl','ompl':load('ompl.yaml'),
        'moveit_controller_manager':'moveit_simple_controller_manager/MoveItSimpleControllerManager',
        'moveit_simple_controller_manager':load('moveit_controllers.yaml'),'moveit_manage_controllers':False,
        'publish_robot_description_semantic':True,'publish_planning_scene':True,'publish_state_updates':True,
        'publish_transforms_updates':True,'publish_geometry_updates':True}
    world=sim/'worlds/workshop.sdf'
    gz=IncludeLaunchDescription(PythonLaunchDescriptionSource(str(share('ros_gz_sim')/'launch/gz_sim.launch.py')),
        launch_arguments={'gz_args':('-r ' if enabled('gui') else '-s -r ')+str(world),'on_exit_shutdown':'true'}.items())
    spawn=node('ros_gz_sim','create',arguments=['-name','dume','-string',xml.replace('.dae"','.glb"'),'-z','0.002'])
    config=str(share('dume_control')/'config/controllers.yaml')
    js=node('controller_manager','spawner',arguments=['joint_state_broadcaster','--controller-manager-timeout','60'])
    actuators=node('controller_manager','spawner',arguments=['base_controller','arm_controller','hand_controller','head_controller',
                        '--inactive','--param-file',config,'--controller-manager-timeout','60'])
    def after(proc,next_steps):
        def on_exit(event,context):
            if event.returncode: return [EmitEvent(event=Shutdown(reason='Bringup process failed'))]
            return next_steps
        return RegisterEventHandler(OnProcessExit(target_action=proc,on_exit=on_exit))
    # Register event handlers before starting any of the short-lived processes.
    apps=[node('dume_assistant','safety'),node('dume_assistant','supervisor',parameters=[
        {'fixture_frame':'map' if enabled('navigation') else 'odom','dataset_directory':arg('recordings'),'record_images':enabled('record_images')}]),
        node('dume_assistant','observations',parameters=[{'detect_people':enabled('people')}]),
        node('moveit_ros_move_group','move_group',parameters=[move_params])]
    if enabled('navigation'):
        apps.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(str(share('dume_navigation')/'launch/navigation.launch.py')),
                      launch_arguments={'slam':arg('mapping')}.items()))
    if arg('view')!='none':
        path=share('dume_bringup')/'rviz'/(arg('view')+'.rviz')
        if not path.is_file(): raise ValueError('Unknown RViz view')
        apps.append(node('rviz2','rviz2',arguments=['-d',str(path)],parameters=[move_params]))
    return [SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH',os.pathsep.join([str(desc.parent),os.getenv('GZ_SIM_RESOURCE_PATH','')])),
            after(spawn,[js]),after(js,[actuators]),after(actuators,apps),gz,
            node('robot_state_publisher','robot_state_publisher',parameters=[description]),
            node('ros_gz_bridge','parameter_bridge',parameters=[{'config_file':str(sim/'config/bridge.yaml')}]),spawn]

def generate_launch_description():
    defaults={'gui':'true','navigation':'true','mapping':'false','people':'false','view':'overview',
              'record_images':'false','recordings':'~/.local/share/dume/recordings'}
    return LaunchDescription([*(DeclareLaunchArgument(k,default_value=v) for k,v in defaults.items()),OpaqueFunction(function=startup)])
