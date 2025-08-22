import numpy as np
from typing import Optional
from isaacsim.core.utils.stage import add_reference_to_stage, get_stage_units
from isaacsim.core.utils.prims import get_prim_at_path
from isaacsim.storage.native import get_assets_root_path
from isaacsim.core.api.robots import Robot
from isaacsim.robot.manipulators.manipulators import SingleManipulator
from isaacsim.robot.manipulators.grippers import ParallelGripper

class CustomFranka:
    def __init__(
        self,
        prim_path: str,
        name: str = "franka_robot",                         
        usd_path: Optional[str] = None,
        position: Optional[np.ndarray] = None,
        orientation: Optional[np.ndarray] = None,
        end_effector_prim_name: str = "panda_rightfinger",
        gripper_dof_names: Optional[list[str]] = None,
        gripper_open_position: Optional[np.ndarray] = None,
        gripper_closed_position: Optional[np.ndarray] = None,
        gripper_deltas: Optional[np.ndarray] = None,
    ) -> None:
        # 기본 USD 경로 처리
        if usd_path is None:
            assets_root = get_assets_root_path()
            usd_path = assets_root + "/Isaac/Robots/Franka/franka.usd"

        # 스테이지에 로봇 USD 추가
        if not get_prim_at_path(prim_path).IsValid():
            add_reference_to_stage(usd_path=usd_path, prim_path=prim_path)

        # 기본 그리퍼 값 설정
        stage_unit = get_stage_units()
        if gripper_dof_names is None:
            gripper_dof_names = ["panda_finger_joint1", "panda_finger_joint2"]
        if gripper_open_position is None:
            gripper_open_position = np.array([0.04, 0.04]) / stage_unit
        if gripper_closed_position is None:
            gripper_closed_position = np.array([0.0, 0.0])
        if gripper_deltas is None:
            gripper_deltas = np.array([0.02, 0.02]) / stage_unit

        # Robot 인스턴스 생성
        self.robot = Robot(prim_path=prim_path, name=name, position=position, orientation=orientation)

        # ParallelGripper 생성
        self.gripper = ParallelGripper(
            end_effector_prim_path=f"{prim_path}/{end_effector_prim_name}",
            joint_prim_names=gripper_dof_names,
            joint_opened_positions=gripper_open_position,
            joint_closed_positions=gripper_closed_position,
            action_deltas=gripper_deltas
        )

        # SingleManipulator 생성
        self.manipulator = SingleManipulator(
            prim_path=prim_path,
            name=name,
            end_effector_prim_name=end_effector_prim_name,
            gripper=self.gripper
        )

        # 초기 조인트 상태 설정 (그리퍼 오픈)
        joints_default_positions = np.zeros(9)
        joints_default_positions[7] = gripper_open_position[0]
        joints_default_positions[8] = gripper_open_position[1]
        self.manipulator.set_joints_default_state(positions=joints_default_positions)

    def get_robot(self):
        """Robot 객체 반환"""
        return self.robot

    def get_gripper(self):
        """Gripper 객체 반환"""
        return self.gripper

    def get_manipulator(self):
        """Manipulator 객체 반환"""
        return self.manipulator
