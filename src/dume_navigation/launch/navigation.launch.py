"""Apply chassis-specific settings to the installed Jazzy Nav2 baseline."""
from pathlib import Path
import tempfile
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

def configure(context):
    nav=Path(get_package_share_directory('nav2_bringup'))
    data=yaml.safe_load((nav/'params/nav2_params.yaml').read_text())
    def params(name): return data[name]['ros__parameters']
    for name in ('bt_navigator','controller_server','velocity_smoother'):
        params(name)['odom_topic']='/base_controller/odom'
    for name in ('controller_server','behavior_server','bt_navigator','velocity_smoother','collision_monitor','docking_server'):
        data.setdefault(name,{}).setdefault('ros__parameters',{})['enable_stamped_cmd_vel']=False
    footprint='[[0.32,0.29],[0.32,-0.29],[-0.32,-0.29],[-0.32,0.29]]'
    for name in ('local_costmap','global_costmap'):
        cost=data[name][name]['ros__parameters']
        cost.pop('robot_radius',None)
        cost.update(footprint=footprint,robot_base_frame='base_footprint')
    params('controller_server')['FollowPath']={'plugin':'nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController',
        'desired_linear_vel':.18,'lookahead_dist':.45,'rotate_to_heading_angular_vel':.42,
        'max_angular_accel':.70,'use_collision_detection':True,'allow_reversing':False}
    params('controller_server')['general_goal_checker'].update(xy_goal_tolerance=.075,yaw_goal_tolerance=.10)
    params('planner_server')['GridBased']['tolerance']=.08
    params('velocity_smoother').update(max_velocity=[.24,0.,.65],min_velocity=[-.20,0.,-.65],
        max_accel=[.32,0.,.8],max_decel=[-.32,0.,-.8])
    params('amcl').update(set_initial_pose=True,initial_pose={'x':0.,'y':0.,'z':0.,'yaw':0.})
    params('collision_monitor')['cmd_vel_out_topic']='cmd_vel'
    params('collision_monitor')['base_frame_id']='base_footprint'
    with tempfile.NamedTemporaryFile(mode='w',prefix='dume_nav_',suffix='.yaml',delete=False) as f:
        yaml.safe_dump(data,f)
        path=Path(f.name)
    def cleanup(context): path.unlink(missing_ok=True)
    entry=IncludeLaunchDescription(PythonLaunchDescriptionSource(str(nav/'launch/bringup_launch.py')),
        launch_arguments={'map':str(Path(get_package_share_directory('dume_navigation'))/'maps/workshop.yaml'),
            'params_file':str(path),'use_sim_time':'true','use_composition':'false','autostart':'true',
            'slam':LaunchConfiguration('slam')}.items())
    return [RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=cleanup)])),entry]

def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('slam',default_value='false'),OpaqueFunction(function=configure)])
