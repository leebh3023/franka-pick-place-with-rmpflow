from isaacsim import SimulationApp
simulation_app = SimulationApp({"headless": False})  # GUI 켜고 실행

from isaacsim.core.api import World
import numpy as np
from tasks.pick_place import PickPlace
from controllers.pick_place import PickPlaceController
from controllers.pick_placecopy import PickPlaceControllercopy

# 시뮬레이션 세계 생성
my_world = World(stage_units_in_meters=1.0)

# 목표 위치 설정 (프랑카1의 큐브 목표 위치)
target_position = np.array([0.8, -0.4, 0])
target_position[2] = 0.0515 / 2.0  # 큐브 절반 높이만큼 올림

# 프랑카 전용 PickPlace 태스크 추가
my_task = PickPlace(name="franka_pick_place", target_position=target_position)
my_world.add_task(my_task)
my_world.reset()

# 로봇 객체 획득
my_franka = my_world.scene.get_object("franka_robot1")
my_franka2 = my_world.scene.get_object("franka_robot2")
# my_franka2= my_task.manip2
# my_franka2.initialize()
# my_world.scene.add(my_franka2)
my_franka2.gripper.open()
# 프랑카 전용 PickPlaceController 초기화
my_controller = PickPlaceController(name="controller", robot_articulation=my_franka, gripper=my_franka.gripper)

# franka2 전용 PickPlaceControllercopy 초기화
franka2_controller = PickPlaceControllercopy(name='frank2_controller', robot_articulation=my_franka2, gripper=my_franka2.gripper)

# 태스크 파라미터 가져오기
task_params = my_world.get_task("franka_pick_place").get_params()
articulation_controller = my_franka.get_articulation_controller()
articulation_controller2 = my_franka2.get_articulation_controller()


# 시뮬레이션 루프 시작
while simulation_app.is_running():
    my_world.step(render=True)

    if my_world.is_playing():
        if my_world.current_time_step_index == 0:
            my_world.reset()
            # my_franka2.initialize()
            my_controller.reset()
            franka2_controller.reset()
        if my_world.current_time_step_index < 50:
            continue

        observations = my_world.get_observations()

        # 프랑카1: cube1
        cube_obs = observations[task_params["cube_name"]["value"]]
        robot_obs = observations[task_params["robot_name"]["value"]]
        # print("joint_positions before forward:", robot_obs["joint_positions"]) #얘는 제대로 값이 들어옴

        actions = my_controller.forward(
            picking_position=cube_obs["position"],
            placing_position=cube_obs["target_position"],
            current_joint_positions=robot_obs["joint_positions"],
            end_effector_offset=np.array([0.0, 0.0, -0.001])  # Z 방향으로 2.5cm 내려가기
        )
        articulation_controller.apply_action(actions)

        # 프랑카2: cube2
        # my_franka2.initialize()
        cube2_obs = observations[task_params["cube_name2"]['value']]
        robot2_obs = observations[task_params["robot_name2"]['value']]
        if cube2_obs and robot2_obs:
            if not my_franka2._articulation_view.is_valid():
                print("프랑카2 articulation invalid")
                # my_franka2.initialize()
            print("joint_positions before forward:", robot2_obs["joint_positions"])
            actions2 = franka2_controller.forward(
                picking_position=cube2_obs["position"],
                placing_position=np.array([-0.2, 0.4, 0.05]),  # 프랑카2 목표 위치 (임의)
                current_joint_positions=robot2_obs["joint_positions"],          #지금 얘가 문제임. 자꾸 none값을 받음.
                end_effector_offset=np.array([0.0, 0.0, -0.001])
            )
            articulation_controller2.apply_action(actions2)
            print("actions2 결과:", actions2)

            # try:
            #     articulation_controller2.apply_action(actions2)
            #     print("apply_action 정상 완료")
            # except Exception as e:
            #     print("pply_action 실패:", e)
            
        if my_controller.is_done():
            print("Pick and Place 완료!")


# 시뮬레이션 종료
simulation_app.close()
