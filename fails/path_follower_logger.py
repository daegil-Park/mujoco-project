import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, WrenchStamped
from std_msgs.msg import Float64MultiArray
import numpy as np
import math

class PathFollower(Node):
    def __init__(self):
        super().__init__('path_follower')
        self.sub_path = self.create_subscription(PoseStamped, '/target_pose', self.cb_path, 10)
        self.sub_ft = self.create_subscription(WrenchStamped, '/ft_sensor', self.cb_ft, 10)
        self.pub_cmd = self.create_publisher(Float64MultiArray, '/joint_commands', 10)

        # UR10e DH Parameters
        self.d1 = 0.1807
        self.a2 = -0.6127
        self.a3 = -0.57155
        self.d4 = 0.17415
        self.d5 = 0.11985
        self.d6 = 0.11655 + 0.18

        self.R_w2b = np.array([[-1, 0, 0], [0, -1, 0], [0, 0, 1]])
        
        self.get_logger().info("path_follower_logger started. Waiting for data...")

    def cb_ft(self, msg):
        fx = msg.wrench.force.x
        fy = msg.wrench.force.y
        fz = msg.wrench.force.z
        
        # [수정] print 대신 ROS Logger 사용 (터미널에 확실히 보이게 함)
        # 소수점 2자리까지만 출력
        self.get_logger().info(f"[Force Sensor] X: {fx:.2f} | Y: {fy:.2f} | Z: {fz:.2f}")

    def quaternion_to_matrix(self, q):
        x, y, z, w = q.x, q.y, q.z, q.w
        R = np.array([
            [1 - 2*(y**2 + z**2), 2*(x*y - z*w),     2*(x*z + y*w)],
            [2*(x*y + z*w),     1 - 2*(x**2 + z**2), 2*(y*z - x*w)],
            [2*(x*z - y*w),     2*(y*z + x*w),     1 - 2*(x**2 + y**2)]
        ])
        return R

    def cb_path(self, msg):
        p_w = np.array([msg.pose.position.x, msg.pose.position.y, msg.pose.position.z])
        R_target_world = self.quaternion_to_matrix(msg.pose.orientation)

        p_b = self.R_w2b @ p_w
        x, y, z = p_b
        R_target_base = self.R_w2b.T @ R_target_world

        q = self.solve_ik(x, y, z, R_target_base)
        
        if q is not None:
            m = Float64MultiArray()
            m.data = q
            self.pub_cmd.publish(m)
        else:
            self.get_logger().warn("IK Solution Not Found!")

    def solve_ik(self, x, y, z, R):
        P_tcp = np.array([x, y, z])
        P_wc = P_tcp - self.d6 * R[:, 2] 
        xc, yc, zc = P_wc
        
        try:
            q1 = math.atan2(yc, xc)
            
            r = math.sqrt(xc**2 + yc**2)
            s = zc - self.d1
            D = (r**2 + s**2 - self.a2**2 - self.a3**2) / (2 * self.a2 * self.a3)
            
            if abs(D) > 1.0: return None
            
            q3 = math.atan2(-math.sqrt(1 - D**2), D)
            q2 = math.atan2(s, r) - math.atan2(self.a3 * math.sin(q3), self.a2 + self.a3 * math.cos(q3))
            
            c1, s1 = math.cos(q1), math.sin(q1)
            c23 = math.cos(q2 + q3)
            s23 = math.sin(q2 + q3)
            
            R03 = np.array([
                [c1*c23, -c1*s23, s1],
                [s1*c23, -s1*s23, -c1],
                [s23, c23, 0]
            ])
            
            R36 = R03.T @ R
            
            q5 = math.atan2(math.sqrt(R36[0, 2]**2 + R36[1, 2]**2), R36[2, 2])
            if q5 > 0: q5 = -q5 
            
            q4 = math.atan2(R36[1, 2], R36[0, 2])
            q6 = math.atan2(R36[2, 1], -R36[2, 0])
            
            return [q1, q2, q3, q4, q5, q6]
        except: return None

def main():
    rclpy.init()
    rclpy.spin(PathFollower())
    rclpy.shutdown()

if __name__ == '__main__': main()
