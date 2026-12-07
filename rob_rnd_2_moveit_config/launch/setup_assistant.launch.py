from moveit_configs_utils import MoveItConfigsBuilder
from moveit_configs_utils.launches import generate_setup_assistant_launch


def generate_launch_description():
    moveit_config = MoveItConfigsBuilder("rob_rnd_2", package_name="rob_rnd_2_moveit_config").to_moveit_configs()
    return generate_setup_assistant_launch(moveit_config)
