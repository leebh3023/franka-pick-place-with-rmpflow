import isaacsim.robot_motion.motion_generation as mg
from isaacsim.core.prims import Articulation


class RMPFlowControllercopy(mg.MotionPolicyController):
    def __init__(self, name: str, robot_articulation: Articulation, physics_dt: float = 1.0 / 60.0) -> None:
        # 프랑카 로봇의 RMPFlow 정의
        self.rmpflow = mg.lula.motion_policies.RmpFlow(
            robot_description_path="my_project/my_frank_project/franka2/rmpflow/franka2_robot_descriptor.yaml",         # 조인트 정의 등
            rmpflow_config_path="my_project/my_frank_project/franka2/rmpflow/franka2_rmpflow_common.yaml",       # RMP 노드 구성 설정
            urdf_path="/home/lbh/isaac-sim-4.5.0/my_project/my_frank_project/franka2/franka_description/robots/panda_arm_hand.urdf",  # URDF 경로
            end_effector_frame_name="gripper_center",                                            # 프랑카 손 프레임
            maximum_substep_size=0.00334
        )

        # RMP 정책을 articulation에 연결
        self.articulation_rmp = mg.ArticulationMotionPolicy(robot_articulation, self.rmpflow, physics_dt)

        # 상위 클래스 초기화
        mg.MotionPolicyController.__init__(self, name=name, articulation_motion_policy=self.articulation_rmp)

        # 로봇 초기 위치 설정
        self._default_position, self._default_orientation = (
            self._articulation_motion_policy._robot_articulation.get_world_pose()
        )
        self._motion_policy.set_robot_base_pose(
            robot_position=self._default_position,
            robot_orientation=self._default_orientation
        )

    def reset(self):
        # 초기 위치로 리셋
        mg.MotionPolicyController.reset(self)
        self._motion_policy.set_robot_base_pose(
            robot_position=self._default_position,
            robot_orientation=self._default_orientation
        )