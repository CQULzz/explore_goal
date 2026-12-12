"""Use installed Gazebo launch settings, with a directly managed server process."""
from importlib.machinery import SourceFileLoader
from pathlib import Path
import os
import shlex

from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    path = Path(get_package_share_directory('ros_gz_sim')) / 'launch/gz_sim.launch.py'
    module = SourceFileLoader('ht_gazebo_direct', str(path)).load_module()
    execute = module.ExecuteProcess

    def direct_process(*args, **kwargs):
        # ros_gz_sim builds a fully resolved, shell-quoted command here. The
        # extra /bin/sh neither forwards SIGINT nor waits for orderly cleanup.
        if kwargs.get('name') == 'gazebo' and kwargs.get('shell'):
            kwargs['cmd'] = shlex.split(' '.join(kwargs['cmd']))
            kwargs['shell'] = False
            # Override only Gazebo's world. Never expose terrain to the planner
            # or edit an installed CMU world. Refuse an unfamiliar launch format.
            override = os.getenv("HT_XYTHETA_SIM_WORLD")
            if override:
                world = Path(override).resolve(strict=True)
                indices = [i for i, arg in enumerate(kwargs['cmd']) if arg.endswith('.world')]
                if len(indices) != 1 or world.suffix != '.world':
                    raise ValueError("Expected exactly one Gazebo .world argument")
                kwargs['cmd'][indices[0]] = str(world)
                print("XYTHETA_SIM_WORLD=" + str(world), flush=True)
        return execute(*args, **kwargs)

    module.ExecuteProcess = direct_process
    return module.generate_launch_description()
