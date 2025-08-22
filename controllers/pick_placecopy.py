import isaacsim.robot.manipulators.controllers as manipulators_controllers
from isaacsim.core.prims import Articulation
from isaacsim.robot.manipulators.grippers import ParallelGripper
from .rmpflowcopy import RMPFlowControllercopy

class PickPlaceControllercopy(manipulators_controllers.PickPlaceController):
    def __init__(self, name: str, gripper: ParallelGripper, robot_articulation: Articulation, events_dt=None) -> None:
        if events_dt is None:
            # PickPlace 동작 이벤트 간 시간 간격 (단위: 초)
            events_dt = [0.005, 0.002, 1, 0.05, 0.0008, 0.005, 0.0008, 0.1, 0.0008, 0.008]

        super().__init__(
            name=name,
            cspace_controller=RMPFlowControllercopy(
                name=name + "_cspace_controller",
                robot_articulation=robot_articulation
            ),
            gripper=gripper,
            events_dt=events_dt,
            end_effector_initial_height=0.6  # 프랑카의 pick 시작 높이
        )