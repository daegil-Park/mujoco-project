import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray
from geometry_msgs.msg import WrenchStamped
import numpy as np
import math

class PolishingExecutor(Node):
    def __init__(self):
        super().__init__('polishing_executor')
        
        # 명령 발행 (Joint Angles)
        self.pub_ = self.create_publisher(Float64MultiArray, '/joint_commands', 10)
        
        # 힘 센서 구독
        self.sub_ = self.create_subscription(WrenchStamped, '/ft_sensor', self.ft_callback, 10)

        # UR10e DH Parameters (C++ 코드 참고)
        self.d1 = 0.1273
        self.a2 = -0.612
        self.a3 = -0.5723
        self.d4 = 0.1639
        self.d5 = 0.1157
        self.d6 = 0.0922 + 0.18  # spindle 길이 포함 (0.18)

        self.get_logger().info("Polishing Executor Started.")
        self.get_logger().info("입력 형식: x y z r p y (단위: m, rad)")
        
        # 입력 스레드 시작
        self.create_timer(0.1, self.input_loop)

    def ft_callback(self, msg):
        fx = msg.wrench.force.x
        fy = msg.wrench.force.y
        fz = msg.wrench.force.z
        # 힘 데이터를 받았을 때 로직 처리 (예: 너무 세면 멈춤 등)
        # 여기서는 단순히 출력만 합니다.
        # print(f"\r[Force] x:{fx:.2f} y:{fy:.2f} z:{fz:.2f}", end="")

    def input_loop(self):
        # 사용자 입력을 받아서 처리 (Blocking 방지를 위해 간단히 구현)
        # 실제로는 별도 스레드나 GUI를 쓰는게 좋지만 터미널 입력을 위해 여기서 처리
        try:
            user_input = input("\nTarget Pose (x y z r p y) >> ").strip()
            if not user_input: return
            
            vals = list(map(float, user_input.split()))
            if len(vals) != 6:
                print("Error: 6개의 값을 입력하세요.")
                return

            x, y, z, roll, pitch, yaw = vals
            
            # 1. 역기구학 풀기 (Inverse Kinematics)
            q = self.solve_ik(x, y, z, roll, pitch, yaw)
            
            if q is None:
                print("이동 불가능한 위치입니다 (IK Fail).")
            else:
                print(f"Moving to joints: {np.degrees(q)}")
                msg = Float64MultiArray()
                msg.data = q.tolist()
                self.pub_.publish(msg)

        except ValueError:
            print("숫자만 입력하세요.")
        except Exception as e:
            pass

    def rpy_to_matrix(self, r, p, y):
        # RPY -> Rotation Matrix (Intrinsic XYZ)
        Rx = np.array([[1, 0, 0], [0, math.cos(r), -math.sin(r)], [0, math.sin(r), math.cos(r)]])
        Ry = np.array([[math.cos(p), 0, math.sin(p)], [0, 1, 0], [-math.sin(p), 0, math.cos(p)]])
        Rz = np.array([[math.cos(y), -math.sin(y), 0], [math.sin(y), math.cos(y), 0], [0, 0, 1]])
        return Rz @ Ry @ Rx

    def solve_ik(self, x, y, z, r, p, y_ang):
        # C++ 코드의 로직을 Python으로 변환
        
        # 1. End-Effector Rotation Matrix
        R_ee = self.rpy_to_matrix(r, p, y_ang)
        
        # 2. Wrist Center Position (P_wc)
        # End-Effector 위치에서 d6만큼 뒤로 후퇴 (Z축 방향)
        P_tcp = np.array([x, y, z])
        P_wc = P_tcp - self.d6 * R_ee[:, 2] # Z축이 접근 방향
        
        xc, yc, zc = P_wc
        
        # 3. Joint 1 (Shoulder Pan)
        q1 = math.atan2(yc, xc)
        
        # 4. Joint 2, 3 (Shoulder Lift, Elbow)
        r_dist = math.sqrt(xc**2 + yc**2)
        s = zc - self.d1
        
        # 코사인 법칙
        D = (r_dist**2 + s**2 - self.a2**2 - self.a3**2) / (2 * self.a2 * self.a3)
        
        if abs(D) > 1.0:
            return None # 도달 불가
            
        q3 = math.atan2(-math.sqrt(1 - D**2), D) # Elbow down 솔루션
        q2 = math.atan2(s, r_dist) - math.atan2(self.a3 * math.sin(q3), self.a2 + self.a3 * math.cos(q3))
        
        # 5. Orientation (Wrist joints)
        # Forward Kinematics for R03
        c1, s1 = math.cos(q1), math.sin(q1)
        c2, s2 = math.cos(q2), math.sin(q2)
        c3, s3 = math.cos(q3), math.sin(q3)
        
        R01 = np.array([[c1, 0, s1], [s1, 0, -c1], [0, 1, 0]])
        R12 = np.array([[c2, -s2, 0], [0, 0, -1], [s2, c2, 0]])
        R23 = np.array([[c3, -s3, 0], [s3, c3, 0], [0, 0, 1]])
        
        R03 = R01 @ R12 @ R23
        R36 = R03.T @ R_ee
        
        # Extract q4, q5, q6 from R36
        # C++ 코드의 로직 적용 (45도 오프셋 등 고려 필요할 수 있음)
        # 여기서는 표준 오일러 각 추출 사용
        q5 = math.atan2(math.sqrt(R36[0, 2]**2 + R36[1, 2]**2), R36[2, 2]) # Wrist 2
        q4 = math.atan2(R36[1, 2], R36[0, 2])  # Wrist 1
        q6 = math.atan2(R36[2, 1], -R36[2, 0]) # Wrist 3
        
        # 보정 (C++ 코드 참고) - UR 로봇 특성상 오프셋이 있을 수 있음
        q4 = q4 + math.pi / 2 # 일반적인 UR 보정값 시도
        
        return np.array([q1, q2, q3, q4, q5, q6])

def main():
    rclpy.init()
    node = PolishingExecutor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
