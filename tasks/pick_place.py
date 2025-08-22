from isaacsim.robot.manipulators.manipulators import SingleManipulator
import isaacsim.core.api.tasks as tasks
from typing import Optional
import numpy as np
from Frank_env import CustomFranka
from isaacsim.core.api.objects import DynamicCuboid
from isaacsim.core.utils.prims import is_prim_path_valid
from isaacsim.core.utils.string import find_unique_string_name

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
        # 두 번째 큐브 관련 초기 설정
        self._cube2_initial_position = np.array([0.4, -0.25, 0.0515])
        self._cube2_initial_orientation = np.array([1, 0, 0, 0])
        self._cube2_size = np.array([0.0515, 0.0515, 0.0515])
        self._cube2 = None  # 나중에 생성됨
        return
    
    def set_up_scene(self, scene):

        # 기본 큐브, 로봇 등 부모 클래스의 설정을 그대로 사용
        # super().set_up_scene(scene)
        self._scene = scene

        scene.add_default_ground_plane()
        cube_prim_path = find_unique_string_name(
            initial_name="/World/Cube", is_unique_fn=lambda x: not is_prim_path_valid(x)
        )
        cube_name = find_unique_string_name(initial_name="cube", is_unique_fn=lambda x: not self.scene.object_exists(x))
        self._cube = scene.add(
            DynamicCuboid(
                name=cube_name,
                position=self._cube_initial_position,
                orientation=self._cube_initial_orientation,
                prim_path=cube_prim_path,
                scale=self._cube_size,
                size=1.0,
                color=np.array([0, 0, 1]),
            )
        )


        # 큐브2를 위한 고유 prim path 생성
        cube2_prim_path = find_unique_string_name(
            initial_name="/World/Cube2", 
            is_unique_fn=lambda x: not is_prim_path_valid(x)
        )

        # 큐브2 이름도 고유하게 설정
        cube2_name = find_unique_string_name(
            initial_name="cube2",
            is_unique_fn=lambda x: not self.scene.object_exists(x)
        )

        # 두 번째 큐브 생성 및 씬에 추가
        self._cube2 = scene.add(
            DynamicCuboid(
                name=cube2_name,
                position=self._cube2_initial_position,
                orientation=self._cube2_initial_orientation,
                prim_path=cube2_prim_path,
                scale=self._cube2_size,
                size=1.0,
                color=np.array([1.0, 0.0, 0.0]),  # 빨간색
            )
        )

        # 태스크 오브젝트에 등록 (중요)
        self._task_objects[self._cube2.name] = self._cube2
        self._task_objects[self._cube.name] = self._cube
        self._robot, self._robot2 = self.set_robot()
        scene.add(self._robot)
        scene.add(self._robot2)
        self._task_objects[self._robot.name] = self._robot
        self._task_objects[self._robot2.name] = self._robot2
        self._move_task_objects_to_their_frame()
        return

    def get_params(self) -> dict:
        params_representation = super().get_params()
        position2, orientation2 = self._cube2.get_local_pose()
        params_representation["cube_position2"] = {"value": position2, "modifiable": True}
        params_representation["cube_orientation2"] = {"value": orientation2, "modifiable": True}
        params_representation["target_position2"] = {"value": self._target_position, "modifiable": True}
        params_representation["cube_name2"] = {"value": self._cube2.name, "modifiable": False}
        params_representation["robot_name2"] = {"value": self._robot2.name, "modifiable": False}
        return params_representation

    def get_observations(self) -> dict:
        # 부모의 관찰값 가져오기
        observations = super().get_observations()

        # 큐브2의 위치, 회전 가져오기
        cube2_position, cube2_orientation = self._cube2.get_local_pose()
        joints_state = self._robot2.get_joints_state()
        end_effector_position, _ = self._robot2.end_effector.get_local_pose()
        # 기존 관찰값에 추가
        observations[self._cube2.name] = {
            "position": cube2_position,
            "orientation": cube2_orientation,
            "target_position": self._target_position,
        }
        observations[self._robot2.name] = {
                "joint_positions": joints_state.positions,
                "end_effector_position": end_effector_position,
        }
        return observations

    def set_robot(self):
        # 첫 번째 로봇
        self.franka1 = CustomFranka(
            prim_path="/World/Franka1",
            position=np.array([0.85, 0.0, 0.0]),
            name="franka_robot1"
        )

        # 두 번째 로봇
        self.franka2 = CustomFranka(
            prim_path="/World/Franka2",
            position=np.array([-0.2, 0.0, 0.0]),
            name="franka_robot2"
        )

        # 두 번째 매니퓰레이터는 외부에서 접근 가능하도록 속성으로 보관
        self.manip2 = self.franka2.get_manipulator()

        # 첫 번째 매니퓰레이터는 태스크 내부에 자동 등록되도록 반환
        return self.franka1.get_manipulator(), self.franka2.get_manipulator()
