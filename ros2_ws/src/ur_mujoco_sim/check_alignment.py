import numpy as np
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
from stl import mesh
import os

# ================= [사용자 설정] =================
# 1. 파일 경로 (실제 파일이 있는 경로로 수정하세요)
stl_path = "/home/jun/ros2_ws/src/ur_mujoco_sim/urdf/workpiece.stl" 
txt_path = "/home/jun/ros2_ws/data/processed_waypoints.txt"

# 2. URDF에서 설정한 작업물 위치 (매우 중요!)
# 아까 <joint name="world_to_workpiece">의 <origin xyz="..."> 값입니다.

workpiece_offset = np.array([0.0, 0.0, 0.0]) 
# ===============================================

def load_path(filename):
    points = []
    if not os.path.exists(filename):
        print(f"❌ 경로 파일을 찾을 수 없습니다: {filename}")
        return np.array([])
    
    with open(filename, 'r') as f:
        for line in f:
            line = line.strip()
            if not line or line.startswith('#'): continue
            
            # 공백 또는 쉼표로 분리
            parts = line.replace(',', ' ').split()
            try:
                # x, y, z (앞의 3개 값만 사용)
                x, y, z = float(parts[0]), float(parts[1]), float(parts[2])
                points.append([x, y, z])
            except (ValueError, IndexError):
                continue
    return np.array(points)

def visualize():
    fig = plt.figure(figsize=(10, 8))
    ax = fig.add_subplot(111, projection='3d')
    ax.set_title("Robot Path vs Workpiece Alignment Check")

    # 1. 로봇 베이스 (0,0,0) 표시
    ax.scatter([0], [0], [0], color='black', s=100, label='Robot Base (0,0,0)')
    ax.text(0, 0, 0, " Base", color='black')

    # 2. STL 메쉬 로드 및 표시
    if os.path.exists(stl_path):
        print(f"📦 STL 로드 중: {stl_path}")
        your_mesh = mesh.Mesh.from_file(stl_path)
        
        # URDF 오프셋 적용 (이동)
        your_mesh.translate(workpiece_offset)
        
        # 3D Plot팅을 위한 컬렉션 생성
        poly = Poly3DCollection(your_mesh.vectors, alpha=0.3)
        poly.set_facecolor([0, 0, 1]) # 파란색
        ax.add_collection3d(poly)
        
        # 축 스케일 자동 조정을 위해 메쉬의 범위 계산
        scale = your_mesh.points.flatten()
        ax.auto_scale_xyz(scale, scale, scale)
    else:
        print(f"❌ STL 파일을 찾을 수 없습니다: {stl_path}")

    # 3. 경로(Path) 로드 및 표시
    path_points = load_path(txt_path)
    if len(path_points) > 0:
        print(f"📍 경로 포인트 {len(path_points)}개 로드됨")
        # 점 찍기
        ax.scatter(path_points[:,0], path_points[:,1], path_points[:,2], c='red', s=10, label='Path Points')
        # 선 잇기
        ax.plot(path_points[:,0], path_points[:,1], path_points[:,2], c='red', alpha=0.6)
        
        # 시작점 표시
        ax.text(path_points[0,0], path_points[0,1], path_points[0,2], " Start", color='red')
    else:
        print("⚠️ 경로 데이터가 비어있습니다.")

    # 그래프 설정
    ax.set_xlabel('X (m)')
    ax.set_ylabel('Y (m)')
    ax.set_zlabel('Z (m)')
    ax.legend()
    
    # 비율 맞추기 (찌그러짐 방지)
    try:
        # X, Y, Z 축 비율 1:1:1로 강제 설정 (Matplotlib 버전에 따라 다를 수 있음)
        ax.set_box_aspect([1,1,1])
    except:
        pass

    plt.show()

if __name__ == "__main__":
    visualize()