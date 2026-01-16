import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from geometry_msgs.msg import WrenchStamped
from std_msgs.msg import Float64MultiArray
import numpy as np
import math
import time

class Bridge2Executor(Node):
    def __init__(self):
        super().__init__('bridge_2_executor')
        
        self.pub_ = self.create_publisher(Float64MultiArray, '/joint_commands', 10)
        self.sub_ft_ = self.create_subscription(WrenchStamped, '/ft_sensor', self.ft_callback, 10)

        # ---------------------------------------------------------
        # [1] 로봇 기구학 파라미터 (UR10e)
        # ---------------------------------------------------------
        self.d1 = 0.1273
        self.a2 = -0.612
        self.a3 = -0.5723
        self.d4 = 0.1639
        self.d5 = 0.1157
        # TCP까지의 길이 (손목 중심 ~ 스핀들 끝)
        self.d6 = 0.0922 + 0.186 

        # ---------------------------------------------------------
        # [2] ㄹ자(Zigzag) 경로 생성
        # ---------------------------------------------------------
        # 작업 영역 설정 (미터 단위)
        start_x, end_x = 0.4, 0.7   # 로봇 앞쪽 40cm ~ 70cm
        start_y, end_y = -0.15, 0.15 # 좌우 -15cm ~ 15cm
        z_height = 0.15              # 바닥에서 15cm 높이 (안전 높이)
        
        self.waypoints = self.generate_zigzag_path(start_x, end_x, start_y, end_y, z_height)
        
        # 경로 보간 (점과 점 사이를 부드럽게 연결)
        # speed_factor를 조절하여 속도 변경 (작을수록 빠름)
        self.full_trajectory = self.interpolate_path(self.waypoints, steps_per_segment=20)
        self.current_idx = 0
        
        # 0.02초(50Hz)마다 제어 루프 실행 (너무 빠르면 물리 엔진이 못 따라감)
        self.timer = self.create_timer(0.02, self.control_loop)
        
        self.get_logger().info(f"경로 생성 완료: 총 {len(self.full_trajectory)}개 포인트")

    def ft_callback(self, msg):
        # 힘 데이터 모니터링
        fx = msg.wrench.force.x
        fy = msg.wrench.force.y
        fz = msg.wrench.force.z
        # 필요시 주석 해제하여 확인
        # print(f"\r[Force] X:{fx:.1f} Y:{fy:.1f} Z:{fz:.1f}", end="")

    def generate_zigzag_path(self, x_min, x_max, y_min, y_max, z):
        points = []
        # 홈 위치에서 시작점으로 이동
        points.append([0.4, 0.0, 0.3]) 
        
        # x축 방향으로 5줄 긋기
        num_lines = 5
        x_step = (x_max - x_min) / (num_lines - 1)
        
        for i in range(num_lines):
            x = x_min + i * x_step
            if i % 2 == 0:
                # 정방향 (Y min -> Y max)
                points.append([x, y_min, z])
                points.append([x, y_max, z])
            else:
                # 역방향 (Y max -> Y min)
                points.append([x, y_max, z])
                points.append([x, y_min, z])
                
        return points

    def interpolate_path(self, points, steps_per_segment):
        traj = []
        for i in range(len(points) - 1):
            p1 = np.array(points[i])
            p2 = np.array(points[i+1])
            for j in range(steps_per_segment):
                t = j / float(steps_per_segment)
                p = (1 - t) * p1 + t * p2
                traj.append(p)
        traj.append(np.array(points[-1]))
        return traj

    def solve_ik(self, x, y, z):
        # ---------------------------------------------------------
        # [3] 수정된 역기구학 (바닥을 보게 강제 설정)
        # ---------------------------------------------------------
        
        # A. 목표 자세 (Rotation Matrix) 정의
        # 무조건 "Z축이 아래(-Z)를 향하도록" 설정
        # R_ee = [X_axis, Y_axis, Z_axis]
        
        # Tool Z축 = World -Z (아래쪽)
        zz = np.array([0, 0, -1]) 
        # Tool Y축 = World -Y (오른쪽)
        yy = np.array([0, -1, 0]) 
        # Tool X축 = World -X (뒤쪽) - 외적 계산: cross(Y, Z)
        xx = np.cross(yy, zz) 
        
        R_ee = np.column_stack((xx, yy, zz))

        # B. 손목 중심(Wrist Center) 위치 계산
        P_tcp = np.array([x, y, z])
        P_wc = P_tcp - self.d6 * R_ee[:, 2] # Z축 반대 방향으로 후퇴
        
        xc, yc, zc = P_wc
        
        # C. 관절 각도 계산
        try:
            # Joint 1 (Shoulder Pan)
            q1 = math.atan2(yc, xc)
            
            # Joint 2, 3 (Shoulder Lift, Elbow)
            r = math.sqrt(xc**2 + yc**2)
            s = zc - self.d1
            
            D = (r**2 + s**2 - self.a2**2 - self.a3**2) / (2 * self.a2 * self.a3)
            
            # 도달 불가능한 위치인 경우
            if abs(D) > 1.0:
                return None
                
            q3 = math.atan2(-math.sqrt(1 - D**2), D) # Elbow Down 형상
            q2 = math.atan2(s, r) - math.atan2(self.a3 * math.sin(q3), self.a2 + self.a3 * math.cos(q3))
            
            # Joint 4, 5, 6 (Wrist Orientation)
            # R03 계산 (베이스에서 엘보우까지 회전)
            c1, s1 = math.cos(q1), math.sin(q1)
            c2, s2 = math.cos(q2), math.sin(q2)
            c3, s3 = math.cos(q3), math.sin(q3)
            
            R01 = np.array([[c1, 0, s1], [s1, 0, -c1], [0, 1, 0]])
            R12 = np.array([[c2, -s2, 0], [0, 0, -1], [s2, c2, 0]])
            R23 = np.array([[c3, -s3, 0], [s3, c3, 0], [0, 0, 1]])
            
            R03 = R01 @ R12 @ R23
            
            # R36 = R03^T * R_ee
            R36 = R03.T @ R_ee
            
            # 오일러 각 추출
            q5 = math.atan2(math.sqrt(R36[0, 2]**2 + R36[1, 2]**2), R36[2, 2])
            q4 = math.atan2(R36[1, 2], R36[0, 2])
            q6 = math.atan2(R36[2, 1], -R36[2, 0])
            
            # [중요] UR 로봇 손목 보정 (90도 회전)
            # 로봇이 옆으로 눕는 문제를 해결하는 핵심 파트
            q4 = q4 + math.pi / 2  
            q5 = q5 - math.pi      # 손목이 반대로 꺾이는 경우 보정

            return [q1, q2, q3, q4, q5, q6]
            
        except Exception:
            return None

    def control_loop(self):
        if self.current_idx >= len(self.full_trajectory):
            self.get_logger().info("작업 완료. 처음으로 돌아갑니다.")
            self.current_idx = 0
            return

        target_pos = self.full_trajectory[self.current_idx]
        
        # IK 계산
        q = self.solve_ik(target_pos[0], target_pos[1], target_pos[2])
        
        if q is not None:
            # IK 성공 시 명령 전송
            msg = Float64MultiArray()
            msg.data = q
            self.pub_.publish(msg)
            self.current_idx += 1
        else:
            # IK 실패 시 (도달 불가 영역) 로그 출력하고 건너뜀 (멈춤 방지)
            # self.get_logger().warn(f"이동 불가 위치: {target_pos}")
            self.current_idx += 1

def main(args=None):
    rclpy.init(args=args)
    node = Bridge2Executor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
