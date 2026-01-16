import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
import time
import math
import os
import sys
import numpy as np

class PathGenerator(Node):
    def __init__(self):
        super().__init__('path_generator')
        self.pub = self.create_publisher(PoseStamped, '/target_pose', 10)
        self.file_path = self.select_path_file()
        self.raw_waypoints = []
        self.interpolated_path = []
        self.current_idx = 0
        
        if self.file_path:
            self.load_raw_waypoints()
            if self.raw_waypoints:
                # 5cm/s 속도로 점과 점 사이를 촘촘하게 채움 (안 움직이는 문제 해결)
                self.interpolate_path(speed=0.05, dt=0.01)
                
                self.get_logger().info(f"✅ 경로 생성 완료: {len(self.interpolated_path)}개 점. 2초 뒤 시작...")
                time.sleep(2.0)
                self.timer = self.create_timer(0.01, self.timer_callback)
            else:
                self.get_logger().error("❌ 파일이 비었습니다.")
        else:
            sys.exit(1)

    def select_path_file(self):
        current_dir = os.path.dirname(os.path.abspath(__file__))
        txt_files = [f for f in os.listdir(current_dir) if f.endswith('.txt')]
        txt_files.sort()
        if not txt_files: return None
        print("\n" + "="*50); print(" 📂 경로 파일 선택:"); 
        for i, fn in enumerate(txt_files): print(f" {i+1}. {fn}")
        print("="*50)
        while True:
            try:
                choice = input(" 번호 입력: ")
                idx = int(choice) - 1
                if 0 <= idx < len(txt_files): return txt_files[idx]
            except: pass

    def load_raw_waypoints(self):
        try:
            with open(self.file_path, 'r') as f:
                lines = f.readlines()
                for line in lines:
                    parts = [float(x) for x in line.strip().split() if x.strip()]
                    if len(parts) >= 3:
                        if len(parts) < 6: parts.extend([0.0]*(6-len(parts)))
                        self.raw_waypoints.append(parts[:6])
        except Exception as e:
            self.get_logger().error(f"Failed to load: {e}")

    def interpolate_path(self, speed=0.05, dt=0.01):
        if not self.raw_waypoints: return
        # 시작점 대기
        start_pt = self.raw_waypoints[0]
        for _ in range(50): self.interpolated_path.append(start_pt)

        for i in range(len(self.raw_waypoints) - 1):
            p1 = np.array(self.raw_waypoints[i][:3])
            p2 = np.array(self.raw_waypoints[i+1][:3])
            dist = np.linalg.norm(p2 - p1)
            if dist < 0.001: continue
            
            steps = int(dist / (speed * dt))
            if steps < 1: steps = 1
            
            rpy1 = np.array(self.raw_waypoints[i][3:])
            rpy2 = np.array(self.raw_waypoints[i+1][3:])

            for s in range(steps):
                alpha = s / float(steps)
                interp_pos = (1-alpha)*p1 + alpha*p2
                interp_rpy = (1-alpha)*rpy1 + alpha*rpy2
                self.interpolated_path.append(list(interp_pos) + list(interp_rpy))
        self.interpolated_path.append(self.raw_waypoints[-1])

    def euler_to_quaternion(self, roll, pitch, yaw):
        qx = np.sin(roll/2) * np.cos(pitch/2) * np.cos(yaw/2) - np.cos(roll/2) * np.sin(pitch/2) * np.sin(yaw/2)
        qy = np.cos(roll/2) * np.sin(pitch/2) * np.cos(yaw/2) + np.sin(roll/2) * np.cos(pitch/2) * np.sin(yaw/2)
        qz = np.cos(roll/2) * np.cos(pitch/2) * np.sin(yaw/2) - np.sin(roll/2) * np.sin(pitch/2) * np.cos(yaw/2)
        qw = np.cos(roll/2) * np.cos(pitch/2) * np.cos(yaw/2) + np.sin(roll/2) * np.sin(pitch/2) * np.sin(yaw/2)
        return [qx, qy, qz, qw]

    def timer_callback(self):
        if self.current_idx < len(self.interpolated_path):
            point = self.interpolated_path[self.current_idx]
            msg = PoseStamped()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = "world"
            msg.pose.position.x = point[0]
            msg.pose.position.y = point[1]
            msg.pose.position.z = point[2]
            
            roll, pitch, yaw = point[3], point[4], point[5]
            
            # [평면/곡면 자동 구분]
            # 각도가 0에 가까우면 수직(-90도) 강제, 아니면 그대로 사용
            if abs(roll) < 0.001 and abs(pitch) < 0.001 and abs(yaw) < 0.001:
                pitch = -1.57 

            q = self.euler_to_quaternion(roll, pitch, yaw)
            msg.pose.orientation.x = q[0]
            msg.pose.orientation.y = q[1]
            msg.pose.orientation.z = q[2]
            msg.pose.orientation.w = q[3]

            self.pub.publish(msg)
            if self.current_idx % 100 == 0:
                self.get_logger().info(f"Moving... Cur: {point[:3]}")
            self.current_idx += 1

def main():
    rclpy.init(); node = PathGenerator()
    try: rclpy.spin(node)
    except: pass
    finally: node.destroy_node(); rclpy.shutdown()

if __name__ == '__main__': main()
