import numpy as np
import matplotlib.pyplot as plt
from scipy.interpolate import griddata # 핵심 라이브러리 추가

# 1. 파일 읽기
file_path = "/home/jun/ros2_ws/data/planned_path.txt"

try:
    data = np.loadtxt(file_path)
    # 원본 데이터 분리
    x_raw = data[:, 0]
    y_raw = data[:, 1]
    z_raw = data[:, 2] # Z값 전체를 가져옴
except:
    # 테스트용 더미 데이터 (약간 기울어진 평면 생성)
    print("파일이 없어 더미 데이터를 생성합니다.")
    x_raw = np.random.uniform(0.25, 0.75, 1000)
    y_raw = np.random.uniform(-0.45, 0.6, 1000)
    # Z가 평면이 아니라 X, Y에 따라 변한다고 가정 (곡면/경사면 시뮬레이션)
    z_raw = 0.05 + 0.1 * x_raw + 0.05 * y_raw 

# 영역 계산
x_min, x_max = min(x_raw), max(x_raw)
y_min, y_max = min(y_raw), max(y_raw)

# ====================================================
# [파라미터 설정]
# ====================================================
TOOL_DIAMETER_MM = 100.0        
TOOL_RADIUS = (TOOL_DIAMETER_MM / 1000) / 2 
OVERLAP_RATIO = 0.3             

# 2. 안전 작업 영역 (Safe Zone) 계산
x_start = x_min + TOOL_RADIUS
x_end   = x_max - TOOL_RADIUS
y_start = y_min + TOOL_RADIUS
y_end   = y_max - TOOL_RADIUS

# 3. 경로 좌표 생성 (X, Y만 먼저 생성)
effective_width = (TOOL_RADIUS * 2) * (1 - OVERLAP_RATIO)
num_passes = int(np.ceil((x_end - x_start) / effective_width))
x_coords = np.linspace(x_start, x_end, num_passes + 1)

path_x = []
path_y = []

for i, x in enumerate(x_coords):
    if i % 2 == 0:
        # 아래 -> 위
        path_x.extend([x, x])
        path_y.extend([y_start, y_end])
    else:
        # 위 -> 아래
        path_x.extend([x, x])
        path_y.extend([y_end, y_start])

# 리스트를 배열로 변환
query_points = np.column_stack((path_x, path_y))

# ====================================================
# [핵심] Z축 보간 (Interpolation)
# 원본 데이터(raw)를 기반으로 새 좌표(query)의 Z값을 찾아냄
# ====================================================
# method='linear': 점과 점 사이를 평면으로 연결 (일반적)
# method='nearest': 가장 가까운 점의 높이 사용 (계단식)
# method='cubic': 곡선으로 부드럽게 연결 (데이터가 조밀할 때 좋음)
z_interpolated = griddata((x_raw, y_raw), z_raw, query_points, method='linear')

# 만약 보간 실패(NaN)시 가장 가까운 값으로 대체 (안전장치)
mask_nan = np.isnan(z_interpolated)
if np.any(mask_nan):
    z_nearest = griddata((x_raw, y_raw), z_raw, query_points, method='nearest')
    z_interpolated[mask_nan] = z_nearest[mask_nan]

# 최종 웨이포인트 합치기 (X, Y, Z)
final_waypoints = np.column_stack((query_points, z_interpolated))

# 4. 결과 확인 및 플롯
print(f"Generated Waypoints: {len(final_waypoints)}")
print(f"Z-height range: {min(z_interpolated):.4f} ~ {max(z_interpolated):.4f}")

# 3D 시각화
fig = plt.figure(figsize=(10, 8))
ax = fig.add_subplot(111, projection='3d')

# 원본 데이터 (희미하게 점으로 표시)
ax.scatter(x_raw, y_raw, z_raw, c='gray', s=1, alpha=0.3, label='Original Mesh Points')

# 생성된 경로 (빨간색 선) 
ax.plot(final_waypoints[:, 0], final_waypoints[:, 1], final_waypoints[:, 2],'r-o', linewidth=2, markersize=4, label='Polishing Path (Z-aligned)')

ax.set_xlabel('X')
ax.set_ylabel('Y')
ax.set_zlabel('Z')
ax.legend()
ax.set_title("Path Planning with Z-axis Surface Following")

# 비율 맞춤 (축 왜곡 방지)
# ax.set_box_aspect([1,1,0.3]) # Z축 과장해서 보기 위함

plt.show()

# 저장
np.savetxt('processed_waypoints.txt', final_waypoints, fmt='%.6f')