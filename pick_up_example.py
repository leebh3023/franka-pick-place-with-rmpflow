from isaacsim import SimulationApp
simulation_app = SimulationApp({"headless": False})  # GUI 켜고 실행

from isaacsim.core.api import World
import numpy as np
from tasks.pick_place import PickPlace
from controllers.pick_place import PickPlaceController
from controllers.pick_placecopy import PickPlaceControllercopy

# 시뮬레이션 세계 생성
my_world = World(stage_units_in_meters=1.0)

# 목표 위치 설정 (바닥 위에 큐브가 올려질 위치)
target_position = np.array([-0.3, 0.6, 0])
target_position[2] = 0.0515 / 2.0  # 큐브 절반 높이만큼 올림

# 프랑카 전용 PickPlace 태스크 추가
my_task = PickPlace(name="franka_pick_place", target_position=target_position)
my_world.add_task(my_task)
my_world.reset()

# 로봇 객체 획득
my_franka = my_world.scene.get_object("franka_robot1")
my_franka2= my_world.scene.add(my_task.manip2)

# 프랑카 전용 PickPlaceController 초기화
my_controller = PickPlaceController(name="controller", robot_articulation=my_franka, gripper=my_franka.gripper)

# franka2 전용 PickPlaceControllercopy 초기화
franka2_controller = PickPlaceController(name='frank2_controller', robot_articulation=my_franka2, gripper=my_franka2.gripper)

# 태스크 파라미터 가져오기
task_params = my_world.get_task("franka_pick_place").get_params()
articulation_controller = my_franka.get_articulation_controller()

# 시뮬레이션 루프 시작
while simulation_app.is_running():
    my_world.step(render=True)

    if my_world.is_playing():
        if my_world.current_time_step_index == 0:
            my_world.reset()
            my_controller.reset()
            franka2_controller.reset()

        observations = my_world.get_observations()

        # 큐브 위치 및 목표 위치 관측값
        cube_obs = observations[task_params["cube_name"]["value"]]
        robot_obs = observations[task_params["robot_name"]["value"]]

        actions = my_controller.forward(
            picking_position=cube_obs["position"],
            placing_position=cube_obs["target_position"],
            current_joint_positions=robot_obs["joint_positions"],
            end_effector_offset=np.array([0.0, 0.0, -0.001])  # Z 방향으로 2.5cm 내려가기
        )

        if my_controller.is_done():
            print("✅ Pick and Place 완료!")

        articulation_controller.apply_action(actions)

# 시뮬레이션 종료
simulation_app.close()
