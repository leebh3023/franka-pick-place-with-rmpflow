import re
import os

def add_prefix_to_urdf(urdf_text: str, prefix: str) -> str:
    tag_patterns = [
        (r'(<robot\s+name=")([^"]+)', r'\1' + prefix + r'\2'),
        (r'(<link\s+name=")([^"]+)', r'\1' + prefix + r'\2'),
        (r'(<joint\s+name=")([^"]+)', r'\1' + prefix + r'\2'),
        (r'(<parent\s+link=")([^"]+)', r'\1' + prefix + r'\2'),
        (r'(<child\s+link=")([^"]+)', r'\1' + prefix + r'\2'),
        (r'(<mimic\s+joint=")([^"]+)', r'\1' + prefix + r'\2'),
    ]

    for pattern, replacement in tag_patterns:
        urdf_text = re.sub(pattern, replacement, urdf_text)
    return urdf_text

# 경로 설정
src_urdf_path = "../franka1/franka_description/robots/panda_arm_hand.urdf"
dst_urdf_path = "franka_description/robots/panda_arm_hand.urdf"

# 디렉토리 생성
os.makedirs(os.path.dirname(dst_urdf_path), exist_ok=True)

# URDF 로드 및 변환
with open(src_urdf_path, "r") as f:
    original_urdf = f.read()

prefixed_urdf = add_prefix_to_urdf(original_urdf, "franka2_")

# 저장
with open(dst_urdf_path, "w") as f:
    f.write(prefixed_urdf)

print("✅ 변환 완료: prefix 'franka2_' 적용됨")
print(f"→ 저장 위치: {dst_urdf_path}")
