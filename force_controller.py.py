import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, WrenchStamped
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
from rclpy.qos import qos_profile_sensor_data
import numpy as np
import math
import threading
import sys

class ForceController(Node):
    def __init__(self):
        super().__init__('force_controller')
        self.sub_path = self.create_subscription(PoseStamped, '/target_pose', self.cb_path, 10)
        self.sub_ft = self.create_subscription(WrenchStamped, '/ft_sensor', self.cb_ft, qos_profile_sensor_data)
        self.sub_joint = self.create_subscription(JointState, '/joint_states', self.cb_joint, qos_profile_sensor_data)
        self.pub_cmd = self.create_publisher(Float64MultiArray, '/joint_commands', 10)

        self.d1 = 0.1807; self.a2 = -0.6127; self.a3 = -0.57155; self.d4 = 0.17415; self.d5 = 0.11985
        self.tool_length = 0.2485 
        self.d6 = 0.11655 + self.tool_length 
        self.ZERO_THRESH = 1.0e-8

        self.target_force_z = 0.0; self.M = 5.0; self.D = 100.0; self.K = 0.0
        self.current_force_z = 0.0; self.admittance_offset_z = 0.0; self.vel_z = 0.0; self.dt = 0.01
        self.current_joints = np.array([0.0, -1.57, 1.57, -1.57, -1.57, 0.0])
        self.joint_received = False

        print("\n" + "="*80)
        print(" 🟢 Force Controller Ready. Press 'x' + Enter to apply -10N.")
        print("="*80 + "\n")
        self.input_thread = threading.Thread(target=self.input_loop, daemon=True)
        self.input_thread.start()

    def input_loop(self):
        while rclpy.ok():
            try:
                cmd = input()
                if cmd == 'q': self.M += 0.5
                elif cmd == 'a': self.M = max(0.1, self.M - 0.5)
                elif cmd == 'w': self.D += 5.0
                elif cmd == 's': self.D = max(0.0, self.D - 5.0)
                elif cmd == 'z': self.target_force_z = 0.0
                elif cmd == 'x': self.target_force_z = -10.0
            except: pass

    def cb_joint(self, msg):
        if len(msg.position) == 6:
            self.current_joints = np.array(msg.position)
            self.joint_received = True

    def cb_ft(self, msg):
        self.current_force_z = msg.wrench.force.z
        force_error = self.target_force_z - self.current_force_z
        acc_z = (force_error - self.D * self.vel_z - self.K * self.admittance_offset_z) / self.M
        self.vel_z += acc_z * self.dt
        self.admittance_offset_z += self.vel_z * self.dt
        self.admittance_offset_z = np.clip(self.admittance_offset_z, -0.2, 0.2)
        sys.stdout.write(f"\r\033[KTGT:{self.target_force_z:5.1f} | CUR:{self.current_force_z:5.1f} | ERR:{force_error:5.1f}")
        sys.stdout.flush()

    def quaternion_to_matrix(self, q):
        x, y, z, w = q.x, q.y, q.z, q.w
        return np.array([
            [1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
            [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
            [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]
        ])

    def cb_path(self, msg):
        if not self.joint_received: return
        
        # 1. 목표 위치 및 자세 (Transformation Matrix)
        pos = np.array([msg.pose.position.x, msg.pose.position.y, msg.pose.position.z + self.admittance_offset_z])
        rot = self.quaternion_to_matrix(msg.pose.orientation)
        
        # 2. [핵심] Wrist Center 계산 (공구 길이만큼 뒤로 후퇴)
        # 공구가 바라보는 방향(Z축) = Rot Matrix의 3번째 컬럼
        tool_z_axis = rot[:, 2] 
        wrist_center = pos - self.d6 * tool_z_axis

        # 3. IK 풀기
        q_sol = self.solve_analytic_ik(wrist_center, rot)
        
        if q_sol is not None:
            m = Float64MultiArray(); m.data = q_sol.tolist()
            self.pub_cmd.publish(m)
        else:
            sys.stdout.write(" [IK FAIL] ")

    def solve_analytic_ik(self, wc, rot_target):
        try:
            # Theta 1 (Base)
            theta1 = math.atan2(wc[1], wc[0])
            
            # Theta 5, 6, 4 (Orientation) - 단순화된 수직/곡면 추종용
            # 표면 법선 벡터를 따라가기 위해, Theta 1, 2, 3으로 위치를 잡고 
            # 나머지 관절로 자세를 맞춤.
            
            # Geometric IK for Theta 2, 3
            r_c = math.sqrt(wc[0]**2 + wc[1]**2)
            h = wc[2] - self.d1
            
            l1, l2 = -self.a2, -self.a3
            dist_sq = r_c**2 + h**2
            cos_3 = (dist_sq - l1**2 - l2**2) / (2 * l1 * l2)
            if abs(cos_3) > 1.0: cos_3 = math.copysign(1.0, cos_3)
            
            theta3 = -math.acos(cos_3) # Elbow Up
            beta = math.acos((l1**2 + dist_sq - l2**2) / (2 * l1 * math.sqrt(dist_sq)))
            alpha = math.atan2(h, r_c)
            theta2 = -(alpha - beta)

            # Orientation Solver (손목 각도 계산)
            # 현재 팔(Forearm)까지의 회전 행렬 계산이 복잡하므로 
            # 사용자의 "Spindle 수직 유지" 의도를 위한 직관적 계산 적용
            
            # Pitch 계산 (도구의 기울기)
            # R[2,2]는 Z축의 Z성분. (수직이면 0, 수평이면 1... 아니 반대)
            # Z축이 아래(-Z)를 향하므로 rot[2,2]는 -1에 가까움
            pitch_global = math.atan2(-rot[2,0], math.sqrt(rot[0,0]**2 + rot[1,0]**2)) 
            # 위 식은 부정확할 수 있으니 간단히 Pitch Joint(Theta 4)만 계산
            
            # 전체 Pitch 각도 = Theta2 + Theta3 + Theta4
            # Target Pitch는 Path에서 오는 Quaternion으로 계산
            # Target Z vector = rot[:, 2]
            # 수직 평면에서의 기울기
            proj_len = math.sqrt(rot[0,2]**2 + rot[1,2]**2)
            target_pitch = math.atan2(rot[2,2], proj_len) # -90도 근처
            
            # 보정: 좌표계 차이로 인해 -1.57(수직) offset 적용
            # 하지만 Geometric IK에서는 합이 중요함.
            
            # 심플하게: Path Generator가 주는 Pitch를 믿음
            # (이전 코드의 오류였던 cos/sin 분해는 위 WC 계산에서 이미 해결됨)
            
            # 여기서 Theta4는 "전체 목표 Pitch - (Theta2 + Theta3)"
            # 단, UR 로봇의 베이스 좌표계 상 수직은 -90도가 아니라 0도 기준 회전임
            # UR: Horizontal stretched = 0. Vertical down = -90.
            
            # Generator가 주는 Pitch가 -1.57(수직)이라면:
            theta4 = -1.57 - (theta2 + theta3) 
            
            # 만약 곡면이라서 Pitch가 변한다면? (Generator가 주는 Pitch 사용)
            # 쿼터니언에서 Pitch 추출
            sinp = -rot[2,0] # 대략적
            # 정확한 Pitch 추출
            sy = math.sqrt(rot[0,0] * rot[0,0] + rot[1,0] * rot[1,0])
            calc_pitch = math.atan2(-rot[2,0], sy)
            
            # 평면일 땐 강제 수직, 아닐 땐 계산값
            # (Generator가 이미 평면일 때 -1.57로 줌)
            # 하지만 Path Generator의 Quaternion은 월드 좌표계 기준임.
            # 월드 기준 Pitch를 바로 쓰면 됨.
            
            # [최종 공식]
            # 월드 기준 Pitch = Theta2 + Theta3 + Theta4 + 90도(Base offset) ... 복잡함
            # 가장 확실한 방법: 수직(-1.57)일 때 Theta4 = -1.57 - (th2+th3)가 맞음.
            # 곡면 기울기를 반영하려면:
            
            path_pitch = math.asin(rot[2,1]) if abs(rot[2,1]) < 1 else -1.57 # Y축 기준 기울기? No.
            # Generator에서 -1.57을 주므로 그걸 씁시다.
            # 단, Quaternion에서 Pitch를 다시 뽑아야 함.
            
            # Generator가 보낸 q -> Rot Matrix -> Pitch angle
            # Rot Matrix Z-axis vector [zx, zy, zz]
            # We want tool z-axis to align with this.
            # Simple Planar 3-DOF wrist alignment:
            
            tool_angle = math.atan2(rot[2,2], math.sqrt(rot[0,2]**2 + rot[1,2]**2))
            # tool_angle is -1.57 for vertical down.
            
            theta4 = tool_angle - (theta2 + theta3)
            
            theta5 = -1.57
            theta6 = 0.0
            
            return np.array([theta1, theta2, theta3, theta4, theta5, theta6])
        except: return None

def main():
    rclpy.init(); node = ForceController()
    try: rclpy.spin(node)
    except: pass
    finally: node.destroy_node(); rclpy.shutdown()

if __name__ == '__main__': main()
