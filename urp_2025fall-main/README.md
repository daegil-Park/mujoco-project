# urp_ws1

ROS 2 Humble용 CVT/PDS/셀 분해 기반 웨이포인트 생성 노드와 TSP 경로 플래너 패키지입니다. RViz에서 바로 확인할 수 있도록 TRANSIENT QoS, 경로 마커, TXT 저장을 제공합니다. `tools/`에는 생성된 경로/웨이포인트를 분석·시각화하는 파이썬 스크립트와 샘플 출력(`planned_path.txt`, `waypoints.txt`)이 포함돼 있습니다.

## 사전 준비
- ROS 2 Humble + colcon
- Python 런타임: numpy, scipy, (mesh 사용 시) trimesh, matplotlib(툴 시각화용)
- 표면 메쉬 파일은 포함돼 있지 않습니다. `mesh_path`에 실제 메쉬 경로를 넘겨 주세요.

## 빌드
```bash
cd ~/urp_ws1
colcon build --packages-select urp_cvt_sampling --symlink-install --merge-install
source install/setup.bash
```

## 실행 (웨이포인트 생성 + 경로 플래너)
메쉬 표면 기준 예시(필요 시 `surface_type:=flat`로 변경). 메쉬를 쓸 경우 `~/meshes/surface.stl` 같은 경로에 STL을 두고 `mesh_path`에 전달하세요:
```bash
ros2 launch urp_cvt_sampling cvt_sampler.launch.py \
  surface_type:=mesh \
  mesh_path:=~/meshes/surface.stl \
  standoff:=0.005 \
  tool_axis:=+Z \
  save_txt_path:=~/waypoints.txt
```

정적 TF (world→map) 예시:
```bash
source /opt/ros/humble/setup.bash
source ~/urp_ws1/install/setup.bash
ros2 run tf2_ros static_transform_publisher 0 0 0 0 0 0 1 world map
```

## 웨이포인트 생성 서비스 호출 예시
```bash
# 중간 크기 영역
ros2 service call /generate_cvt_samples urp_cvt_interfaces/srv/GenerateCVTSamples "{
  x_min: 0.25, x_max: 0.75, y_min: -0.5, y_max: 0.5,
  k: 400,
  tool_width: 0.02,
  overlap: 0.15,
  max_iters: 30,
  eps: 0.001,
  seed: 7,
  grid_step: 0.01
}"

# 큰 영역
ros2 service call /generate_cvt_samples urp_cvt_interfaces/srv/GenerateCVTSamples "{
  x_min: -100.0, x_max: 100.0, y_min: -90.0, y_max: 90.0,
  k: 400,
  tool_width: 5.0,
  overlap: 0.15,
  max_iters: 25,
  eps: 0.002,
  seed: 7,
  grid_step: 2.0
}"
```

## 분석/시각화 도구 (tools/)
- `analyze_path.py`: `planned_path.txt`(x y z roll pitch yaw) 파일을 받아 경로 길이/회전량/커버리지/점수를 계산.
  ```bash
  cd ~/urp_ws1/tools
  python3 analyze_path.py --path planned_path.txt --x-min 0.25 --x-max 0.75 --y-min -0.5 --y-max 0.5
  # pad 지름/가중치 조정 예시:
  # python3 analyze_path.py --path planned_path.txt --x-min ... --x-max ... --y-min ... --y-max ... --pad-diameter 0.15 --w-dist 1.0 --w-rot 0.1 --alpha 1.0 --beta 1.0
  ```
- `visualize_path.py`: 경로 3D 플롯 + X/Y/Z 트렌드 플롯.
  ```bash
  cd ~/urp_ws1/tools
  python3 visualize_path.py --path planned_path.txt
  ```
- `planned_path.txt`, `waypoints.txt`: 샘플 출력(텍스트 포맷 참고용).

## 런치 인자
- `surface_type`(`flat`|`mesh`), `mesh_path`, `standoff`, `tool_axis`
- `publish_rate_hz`, `save_txt_path`
- `waypoints_topic`, `path_topic`, `frame_id`
- `w_dist`, `w_rot`, `max_2opt_iter`, `smooth_window`, `publish_marker`
