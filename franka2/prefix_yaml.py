import os
import yaml
import shutil

# 원본과 대상 경로 설정
SRC_DIR = "../franka1/rmpflow"
DST_DIR = "./rmpflow"

os.makedirs(DST_DIR, exist_ok=True)

# prefix 설정
old_prefix = ""  # 기존에는 prefix 없음
new_prefix = "franka2_"

# 복제 대상 파일
files_to_copy = [
    ("robot_descriptor.yaml", "franka2_robot_descriptor.yaml"),
    ("franka_rmpflow_common.yaml", "franka2_rmpflow_common.yaml")
]


def prefix_joint_or_link(name):
    # 이미 prefix가 붙은 경우 중복 방지
    if name.startswith(new_prefix):
        return name
    return new_prefix + name


def process_robot_descriptor(data):
    if "cspace" in data:
        data["cspace"] = [prefix_joint_or_link(j) for j in data["cspace"]]

    if "root_link" in data:
        data["root_link"] = prefix_joint_or_link(data["root_link"])

    if "cspace_to_urdf_rules" in data:
        for rule in data["cspace_to_urdf_rules"]:
            rule["name"] = prefix_joint_or_link(rule["name"])

    return data


def process_rmpflow_common(data):
    if "body_cylinders" in data:
        for body in data["body_cylinders"]:
            body["name"] = prefix_joint_or_link(body["name"])
    if "body_collision_controllers" in data:
        for ctrl in data["body_collision_controllers"]:
            ctrl["name"] = prefix_joint_or_link(ctrl["name"])
    return data


for src_file, dst_file in files_to_copy:
    src_path = os.path.join(SRC_DIR, src_file)
    dst_path = os.path.join(DST_DIR, dst_file)

    with open(src_path, 'r') as f:
        data = yaml.safe_load(f)

    if "descriptor" in src_file or "robot" in src_file:
        data = process_robot_descriptor(data)
    else:
        data = process_rmpflow_common(data)

    with open(dst_path, 'w') as f:
        yaml.dump(data, f, sort_keys=False)

    print(f"✅ {src_file} → {dst_file} 변환 완료")
