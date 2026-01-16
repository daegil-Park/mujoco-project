import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray

class JointCommandInput(Node):
    def __init__(self):
        super().__init__('joint_command_input')

        self.publisher_ = self.create_publisher(
            Float64MultiArray,
            '/joint_commands',
            10
        )

        self.get_logger().info(
            '각도 6개를 입력하세요 (예: 0 -90 90 0 0 0)'
        )
        self.get_logger().info(
            '종료하려면 q / quit / exit 또는 Ctrl+C'
        )

    def run(self):
        while rclpy.ok():
            try:
                user_input = input('>>> ').strip()

                # 종료 명령
                if user_input.lower() in ['q', 'quit', 'exit']:
                    print('종료합니다.')
                    break

                angles = list(map(float, user_input.split()))

                if len(angles) != 6:
                    print('에러: 각도는 반드시 6개여야 합니다.')
                    continue

                msg = Float64MultiArray()
                msg.data = angles
                self.publisher_.publish(msg)

            except Exception as e:
                print(f'입력 오류: {e}')

def main():
    rclpy.init()
    node = JointCommandInput()
    node.run()
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()

