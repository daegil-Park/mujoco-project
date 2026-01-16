import rclpy
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

class UR10eMover(Node):
    def __init__(self):
        super().__init__('ur10e_mover_node')
        
        # 1. 퍼블리셔(Publisher) 생성
        # 설명: '/joint_trajectory_controller/joint_trajectory'라는 토픽(배관)을 통해
        # 궤적 명령을 쏘아 보냅니다.
        self.publisher_ = self.create_publisher(
            JointTrajectory, 
            '/joint_trajectory_controller/joint_trajectory', 
            10)
        
        # 2초 뒤에 명령을 보내기 위한 타이머 설정
        timer_period = 2.0  
        self.timer = self.create_timer(timer_period, self.timer_callback)
        self.i = 0

    def timer_callback(self):
        if self.i > 0: # 명령을 한 번만 보내고 멈춤
            return

        msg = JointTrajectory()

        # 2. 조인트 이름 지정 (UR10e의 6개 관절)
        # 중요: 하드웨어에 정의된 이름과 토씨 하나라도 틀리면 작동 안 함
        msg.joint_names = [
            'shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint',
            'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint'
        ]

        # 3. 목표 지점(Waypoint) 설정
        point = JointTrajectoryPoint()
        
        # 목표 각도 (단위: 라디안 rad)
        # 예: 1.57 rad = 약 90도
        # [Base, Shoulder, Elbow, Wrist1, Wrist2, Wrist3]
        point.positions = [0.0, -1.57, 1.57, 0.0, 0.0, 0.0]
        
        # 4. 도달 시간 (Duration) - 기계공학적 핵심!
        # 의미: "현재 위치에서 목표 위치까지 5초에 걸쳐서 부드럽게 가라"
        # 이 시간이 너무 짧으면 모터가 감당 못할 토크가 필요해 에러가 남 (Dynamic Limit)
        point.time_from_start.sec = 5
        point.time_from_start.nanosec = 0

        msg.points.append(point)
        
        # 메시지 전송
        self.publisher_.publish(msg)
        self.get_logger().info('궤적 명령 전송 완료! 로봇이 움직여야 합니다.')
        self.i += 1

def main(args=None):
    rclpy.init(args=args)
    node = UR10eMover()
    
    # 노드가 죽지 않고 계속 통신을 듣도록 유지
    rclpy.spin(node)
    
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
