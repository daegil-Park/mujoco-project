import mujoco
import mujoco.viewer
import time
import os
import numpy as np

# ROS 2 라이브러리 임포트
try:
    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import JointState  # <--- 타입 변경됨!
except ImportError:
    print("\n[에러] 'rclpy'를 찾을 수 없습니다!")
    print("👉 터미널에서 'source /opt/ros/humble/setup.bash' -> 'conda activate mujoco_env' 순서로 실행했는지 확인하세요.")
    exit()

# --- 1. ROS 2 수신 노드 (조교님 C++ 코드와 통신) ---
class MuJoCoReceiver(Node):
    def __init__(self):
        super().__init__('mujoco_sim_node')
        
        # ★ 중요: 조교님 코드가 보내는 토픽 이름으로 변경 (/isaac_joint_commands)
        self.subscription = self.create_subscription(
            JointState,
            '/isaac_joint_commands',
            self.listener_callback,
            10)
        
        # 초기 목표값 (홈 자세)
        self.target_pos = np.array([0.0, -1.57, -1.57, -1.57, 1.57, 0.0])
        print("📡 Ready! Listening to C++ Node on '/isaac_joint_commands'...")

    def listener_callback(self, msg):
        # 메시지가 들어오면 목표 각도 업데이트
        # JointState 메시지는 msg.position 에 각도 리스트가 들어있음
        if len(msg.position) >= 6:
            # 6개 관절 값만 가져와서 numpy 배열로 변환
            self.target_pos = np.array(msg.position[:6])

# --- 2. 모델 로드 ---
current_dir = os.path.dirname(os.path.abspath(__file__))
# meshes가 urdf 옆에 있으므로 상대 경로 유지
urdf_path = os.path.join(current_dir, "../urdf/ur10e_combined.urdf")

try:
    model = mujoco.MjModel.from_xml_path(urdf_path)
    data = mujoco.MjData(model)
except ValueError as e:
    print(f"Error loading URDF: {e}")
    exit()

# --- 3. PD 제어 게인 (연구생님이 튜닝한 값) ---
Kp = np.array([100, 100, 100, 10, 10, 10])
Kd = np.array([10, 10, 10, 1, 1, 1])
n_joints = 6

# --- 4. 메인 실행 ---
def main():
    rclpy.init()
    ros_node = MuJoCoReceiver()

    # 시뮬레이션 시작 전 초기 자세 잡기
    if model.nq >= 6:
        data.qpos[:6] = ros_node.target_pos
    mujoco.mj_forward(model, data)

    print("\n✅ Simulation Started. Waiting for commands...")

    with mujoco.viewer.launch_passive(model, data) as viewer:
        start_time = time.time()
        
        while viewer.is_running():
            step_start = time.time()

            # [통신] ROS 메시지 확인 (Non-blocking)
            rclpy.spin_once(ros_node, timeout_sec=0)

            # [제어] PD Control Loop
            q = data.qpos[:n_joints]
            dq = data.qvel[:n_joints]
            error_q = ros_node.target_pos - q
            error_dq = 0 - dq 

            target_torque = (Kp * error_q) + (Kd * error_dq) + data.qfrc_bias[:n_joints]
            data.qfrc_applied[:n_joints] = target_torque

            # 물리 연산
            mujoco.mj_step(model, data)
            viewer.sync()

            # 속도 조절
            time_until_next_step = model.opt.timestep - (time.time() - step_start)
            if time_until_next_step > 0:
                time.sleep(time_until_next_step)
    
    ros_node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()