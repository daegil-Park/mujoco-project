import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from geometry_msgs.msg import WrenchStamped
from std_msgs.msg import Float64MultiArray
from rclpy.qos import qos_profile_sensor_data
import mujoco
import mujoco.viewer
import numpy as np
import time
import os
import sys
import re

class MuJoCoROS2Bridge(Node):
    def __init__(self, selected_surface_file):
        super().__init__('ros2_mujoco_bridge')
        self.script_dir = os.path.dirname(os.path.abspath(__file__))
        os.chdir(self.script_dir)
        
        self.surface_file = selected_surface_file
        assets = {}
        for folder in ["visual", "collision"]:
            path = os.path.join(self.script_dir, folder)
            if os.path.exists(path):
                for fn in os.listdir(path):
                    if fn.lower().endswith(('.stl', '.obj', '.dae')):
                        with open(os.path.join(path, fn), "rb") as f:
                            assets[f"{folder}/{fn}"] = f.read()

        has_surface = False
        if self.surface_file and os.path.exists(self.surface_file):
            with open(self.surface_file, "rb") as f:
                assets[self.surface_file] = f.read()
            has_surface = True

        urdf_files = [f for f in os.listdir('.') if f.endswith('.urdf')]
        if not urdf_files: sys.exit(1)
        
        with open(urdf_files[0], "r") as f: urdf_content = f.read()
        urdf_content = urdf_content.replace("package://ur_description/meshes/ur10e/", "")
        urdf_content = re.sub(r'<transmission.*?>.*?</transmission>', '', urdf_content, flags=re.DOTALL)
        urdf_content = re.sub(r'<gazebo.*?>.*?</gazebo>', '', urdf_content, flags=re.DOTALL)
        
        try:
            temp_model = mujoco.MjModel.from_xml_string(urdf_content, assets=assets)
            mjcf_file = "converted_robot.xml"
            mujoco.mj_saveLastXML(mjcf_file, temp_model)
            with open(mjcf_file, "r") as f: mjcf_xml = f.read()
        except Exception as e:
            print(f"❌ 변환 실패: {e}"); sys.exit(1)

        if has_surface:
            if '</asset>' in mjcf_xml:
                new_asset = f'<mesh name="custom_surf" file="{self.surface_file}" scale="1 1 1"/>\n  </asset>'
                mjcf_xml = mjcf_xml.replace('</asset>', new_asset)
            else:
                new_asset_block = f'<asset>\n    <mesh name="custom_surf" file="{self.surface_file}" scale="1 1 1"/>\n  </asset>\n  <worldbody>'
                mjcf_xml = mjcf_xml.replace('<worldbody>', new_asset_block)

            # [사용자 요청] pos="0.25 0 0" 적용 (바닥 충돌 방지 위해 Z=0.05 띄움)
            # 빨간 공은 Path 시작점(0.2526, -0.4991, 0.107)에 위치
            new_geom = """<worldbody>
    <geom name="workpiece_geom" type="mesh" mesh="custom_surf" pos="0 0 0" rgba="0.8 0.8 0.8 1"/>
    <geom name="debug_path_start" type="sphere" pos="0.2526 -0.4991 0.107" size="0.02" rgba="1 0 0 0.8"/>
"""
            mjcf_xml = mjcf_xml.replace('<worldbody>', new_geom)

        target_body_name = "wrist_3_link"
        if 'name="tool0"' in mjcf_xml: target_body_name = "tool0"
        
        pattern = re.compile(f'(<body[^>]*name="{target_body_name}"[^>]*>)')
        match = pattern.search(mjcf_xml)
        if match:
            tag_end = match.end()
            site_xml = '\n      <site name="ft_site" pos="0 0 0" size="0.01" rgba="1 0 0 1"/>'
            mjcf_xml = mjcf_xml[:tag_end] + site_xml + mjcf_xml[tag_end:]

        sensor_config = """
  <option gravity="0 0 -9.81" timestep="0.0005" integrator="implicitfast"/>
  <sensor>
    <force name="ft_force" site="ft_site"/>
    <torque name="ft_torque" site="ft_site"/>
  </sensor>
</mujoco>
"""
        mjcf_xml = mjcf_xml.replace('</mujoco>', sensor_config)
        
        try:
            self.model = mujoco.MjModel.from_xml_string(mjcf_xml, assets=assets)
            self.data = mujoco.MjData(self.model)
        except Exception as e:
            print(f"❌ 로드 실패: {e}"); sys.exit(1)

        self.pub_ft = self.create_publisher(WrenchStamped, '/ft_sensor', qos_profile_sensor_data)
        self.pub_joint = self.create_publisher(JointState, '/joint_states', qos_profile_sensor_data)
        self.create_subscription(Float64MultiArray, '/joint_commands', self.cmd_cb, 10)
        
        self.kp = np.array([4000, 4000, 3000, 500, 500, 500]) 
        self.kv = np.array([200,  200,  150,  20,  20,  20]) 
        self.torque_limits = np.array([330.0, 330.0, 150.0, 54.0, 54.0, 54.0])
        self.joints = ["shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint", "wrist_1_joint", "wrist_2_joint", "wrist_3_joint"]
        self.init_q = np.array([0.0, -1.57, 1.57, -1.57, -1.57, 0.0])
        self.target_q = self.init_q.copy()
        self.valid_command_received = False
        
        for i, n in enumerate(self.joints):
            jid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, n)
            if jid != -1: self.data.qpos[self.model.jnt_qposadr[jid]] = self.init_q[i]
        mujoco.mj_forward(self.model, self.data)
        
        self.force_offset_z = 0.0
        self.is_calibrated = False
        self.calibration_start_time = time.time()
        self.force_history = []
        
        print("🟢 Bridge Started! (pos='0.25 0 0')")

    def cmd_cb(self, msg):
        if len(msg.data) == 6:
            self.target_q = np.array(msg.data)
            self.valid_command_received = True

    def run(self):
        last_log = time.time()
        with mujoco.viewer.launch_passive(self.model, self.data) as viewer:
            while viewer.is_running() and rclpy.ok():
                step_start = time.time()
                
                current_q = np.zeros(6); current_v = np.zeros(6); dof_idx = []
                for i, n in enumerate(self.joints):
                    jid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, n)
                    current_q[i] = self.data.qpos[self.model.jnt_qposadr[jid]]
                    current_v[i] = self.data.qvel[self.model.jnt_dofadr[jid]]
                    dof_idx.append(self.model.jnt_dofadr[jid])

                target = self.target_q if self.valid_command_received else self.init_q
                
                raw_torque = self.kp * (target - current_q) - self.kv * current_v
                total_torque = raw_torque + self.data.qfrc_bias[dof_idx]
                total_torque = np.clip(total_torque, -self.torque_limits, self.torque_limits)
                self.data.qfrc_applied[dof_idx] = total_torque

                mujoco.mj_step(self.model, self.data)
                viewer.sync()
                
                if int(time.time()*100) % 5 == 0:
                    try:
                        now = self.get_clock().now().to_msg()
                        raw_force_z = self.data.sensor('ft_force').data[2]
                        
                        self.force_history.append(raw_force_z)
                        if len(self.force_history) > 10: self.force_history.pop(0)
                        avg_force_z = sum(self.force_history) / len(self.force_history)
                        
                        if not self.is_calibrated:
                            if time.time() - self.calibration_start_time > 1.0:
                                self.force_offset_z = avg_force_z
                                self.is_calibrated = True
                                print(f"\n⚖️ [영점 완료] 보정값: {self.force_offset_z:.2f}N\n")
                        
                        cal_force_z = avg_force_z - self.force_offset_z
                        
                        f_msg = WrenchStamped()
                        f_msg.header.stamp = now
                        f_msg.header.frame_id = "ft_sensor"
                        f_msg.wrench.force.z = cal_force_z
                        self.pub_ft.publish(f_msg)
                        
                        j_msg = JointState()
                        j_msg.header.stamp = now
                        j_msg.name = self.joints
                        j_msg.position = current_q.tolist()
                        self.pub_joint.publish(j_msg)
                        
                        if time.time() - last_log > 2.0:
                            status = "Tracking" if self.valid_command_received else "Holding"
                            print(f"📡 Force: {cal_force_z:.2f}N | Status: {status}")
                            last_log = time.time()
                    except: pass
                
                rclpy.spin_once(self, timeout_sec=0.0)
                dt = self.model.opt.timestep - (time.time() - step_start)
                if dt > 0: time.sleep(dt)

def main():
    current_dir = os.path.dirname(os.path.abspath(__file__))
    stl_files = [f for f in os.listdir(current_dir) if f.lower().endswith('.stl')]
    selected_file = None
    if stl_files:
        print("\n" + "="*50)
        print(" 📂 Surface 파일 선택:")
        for i, fn in enumerate(stl_files):
            print(f" {i+1}. {fn}")
        print("="*50)
        try:
            choice = input(" 번호 입력 (엔터): ")
            selected_file = stl_files[int(choice)-1]
        except: pass

    rclpy.init()
    MuJoCoROS2Bridge(selected_file).run()
    rclpy.shutdown()

if __name__ == '__main__': main()
