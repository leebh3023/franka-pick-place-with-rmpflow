from isaacsim.robot.manipulators.manipulators import SingleManipulator
from isaacsim.robot.manipulators.grippers import ParallelGripper
from isaacsim.core.utils.stage import add_reference_to_stage
from isaacsim.storage.native import get_assets_root_path
import isaacsim.core.api.tasks as tasks
from typing import Optional
import numpy as np
from isaacsim.core.api.robots import Robot

class PickPlace(tasks.PickPlace):
    def __init__(
        self,
        name: str = "franka_pick_place",
        cube_initial_position: Optional[np.ndarray] = None,
        cube_initial_orientation: Optional[np.ndarray] = None,
        target_position: Optional[np.ndarray] = None,
        offset: Optional[np.ndarray] = None,
    ) -> None:
        tasks.PickPlace.__init__(
            self,
            name=name,
            cube_initial_position=cube_initial_position,
            cube_initial_orientation=cube_initial_orientation,
            target_position=target_position,
            cube_size=np.array([0.0515, 0.0515, 0.0515]),
            offset=offset,
        )
        return

    def set_robot(self) -> SingleManipulator:
        assets_root_path = get_assets_root_path()
        asset_path = assets_root_path + "/Isaac/Robots/Franka/franka.usd"
        
        
        # 프랑카 로봇을 stage에 추가
        add_reference_to_stage(usd_path=asset_path, prim_path="/World/Franka")
        add_reference_to_stage(usd_path=asset_path, prim_path="/World/Franka2")
        franka1 = Robot(prim_path= "/World/Franka",position= np.array([1.0, 0.0, 0.0]))
        franka2 = Robot(prim_path= "/World/Franka2",position= np.array([-0.5, 0.0, 0.0]))

        # 프랑카 병렬 그리퍼 정의
        gripper = ParallelGripper(
            end_effector_prim_path="/World/Franka/panda_rightfinger",
            joint_prim_names=["panda_finger_joint1", "panda_finger_joint2"],
            joint_opened_positions=np.array([0.04, 0.04]),
            joint_closed_positions=np.array([0.0, 0.0]),
            action_deltas=np.array([0.02, 0.02])
        )

        # 프랑카 로봇 매니퓰레이터 생성
        manipulator = SingleManipulator(
            prim_path="/World/Franka",
            name="franka_robot",
            end_effector_prim_name="panda_rightfinger",
            gripper=gripper
        )

        # 초기 관절 상태 설정 (그리퍼 열기)
        joints_default_positions = np.zeros(9)
        joints_default_positions[7] = 0.04
        joints_default_positions[8] = 0.04
        manipulator.set_joints_default_state(positions=joints_default_positions)

        return manipulator
