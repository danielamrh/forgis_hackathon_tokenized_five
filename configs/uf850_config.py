"""What GR00T N1.7 sees and predicts on our cell: fits the datasets of scripts/convert_episodes.py."""

from gr00t.configs.data.embodiment_configs import register_modality_config
from gr00t.data.embodiment_tags import EmbodimentTag
from gr00t.data.types import ActionConfig, ActionFormat, ActionRepresentation, ActionType, ModalityConfig


def action(representation):
    return ActionConfig(rep=representation, type=ActionType.NON_EEF, format=ActionFormat.DEFAULT)


uf850_config = {
    "video": ModalityConfig(delta_indices=[0], modality_keys=["cam2", "cam1"]),  # overhead, wrist
    "state": ModalityConfig(delta_indices=[0], modality_keys=["arm", "gripper"]),
    "action": ModalityConfig(
        delta_indices=list(range(16)),  # 16 steps at 15 a second: 1.07 s
        modality_keys=["arm", "gripper"],
        # the joints as a change from where they are, the gripper as 0 = open, 1 = close
        action_configs=[action(ActionRepresentation.RELATIVE), action(ActionRepresentation.ABSOLUTE)],
    ),
    "language": ModalityConfig(delta_indices=[0], modality_keys=["annotation.human.task_description"]),
}

register_modality_config(uf850_config, embodiment_tag=EmbodimentTag.NEW_EMBODIMENT)
