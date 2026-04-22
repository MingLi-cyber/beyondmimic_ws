import mujoco
import mujoco.viewer
import numpy as np
import time
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu, JointState
from joint_interfaces.msg import JointPositionControl 
from pathlib import Path

# XML 路径处理
xml_path = Path(__file__).parent / "../assets/resource/dex_l1.xml"
IMU_COVARIANCE = [0.0] * 9

class MujocoRosBridge(Node):
    def __init__(self, model, data):
        super().__init__('mujoco_ros_bridge')
        self.model = model
        self.data = data
        
        # 1. 获取执行器数量 (nu)
        self.num_actuators = model.nu
        
        # 2. 核心修正：映射执行器到具体的 qpos/qvel 索引
        # model.actuator_trnid[i, 0] 存储了第 i 个执行器作用的关节 ID
        self.joint_ids = [self.model.actuator_trnid[i, 0] for i in range(self.num_actuators)]
        
        # 获取这些关节在物理状态向量中的起始位置
        self.qpos_adr = [self.model.jnt_qposadr[j_id] for j_id in self.joint_ids]
        self.qvel_adr = [self.model.jnt_dofadr[j_id] for j_id in self.joint_ids]
        
        # 3. 控制参数
        self.kp = 50.0
        self.kd = 5.0
        
        # 4. 初始化目标位置为当前关节实际位置
        self.target_angles = np.array([self.data.qpos[idx] for idx in self.qpos_adr])

        # --- ROS 通信 ---
        self.sub = self.create_subscription(
            JointPositionControl,
            '/hardware/joint_position_control',
            self.control_callback,
            10
        )
        self.pub = self.create_publisher(JointState, '/hardware/joint_state', 10)
        self.imu_pub = self.create_publisher(Imu, '/hardware/imu_state', 10)
        self.imu_frame_id = 'imu'

        self.get_logger().info(f"成功加载 {self.num_actuators} 个执行器映射")

    def control_callback(self, msg):
        """
        处理控制指令：通过名称匹配关节
        """
        for i, name in enumerate(msg.name):
            joint_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, name)
            if joint_id != -1:
                # 找到该关节在执行器列表中的索引
                if joint_id in self.joint_ids:
                    idx_in_actuators = self.joint_ids.index(joint_id)
                    self.target_angles[idx_in_actuators] = msg.position[i]
            else:
                self.get_logger().warn(f"未在模型中找到关节: {name}")

    def get_current_joint_states(self):
        """
        利用映射索引获取当前的关节位置和速度
        """
        curr_pos = np.array([self.data.qpos[idx] for idx in self.qpos_adr])
        curr_vel = np.array([self.data.qvel[idx] for idx in self.qvel_adr])
        return curr_pos, curr_vel
    
        
    def get_sensor_data(self):
        quat = self.data.sensor('imu_quaternion').data # [w, x, y, z]
        accel = self.data.sensor('imu_linear_acceleration').data # [ax, ay, az]
        gyro = self.data.sensor('imu_angular_velocity').data # [gx, gy, gz]
        
        return quat, accel, gyro

    def publish_imu_state(self):
        quat, accel, gyro = self.get_sensor_data()

        msg = Imu()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.imu_frame_id
        msg.orientation.w = float(quat[0])
        msg.orientation.x = float(quat[1])
        msg.orientation.y = float(quat[2])
        msg.orientation.z = float(quat[3])
        msg.orientation_covariance = IMU_COVARIANCE.copy()
        msg.angular_velocity.x = float(gyro[0])
        msg.angular_velocity.y = float(gyro[1])
        msg.angular_velocity.z = float(gyro[2])
        msg.angular_velocity_covariance = IMU_COVARIANCE.copy()
        msg.linear_acceleration.x = float(accel[0])
        msg.linear_acceleration.y = float(accel[1])
        msg.linear_acceleration.z = float(accel[2])
        msg.linear_acceleration_covariance = IMU_COVARIANCE.copy()
        self.imu_pub.publish(msg)


    def publish_feedback(self):
        """
        发布标准 JointState
        """
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        
        curr_pos, curr_vel = self.get_current_joint_states()
        
        for i in range(self.num_actuators):
            joint_id = self.joint_ids[i]
            name = mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_JOINT, joint_id)
            msg.name.append(name)
            msg.position.append(curr_pos[i])
            msg.velocity.append(curr_vel[i])
            msg.effort.append(self.data.ctrl[i])
            
        self.pub.publish(msg)
        self.publish_imu_state()

def main():
    # 1. 加载模型
    if not xml_path.exists():
        print(f"错误: 找不到 XML 文件 {xml_path}")
        return

    model = mujoco.MjModel.from_xml_path(str(xml_path))
    data = mujoco.MjData(model)

    # 2. 初始化 ROS 2
    rclpy.init()
    bridge = MujocoRosBridge(model, data)

    # 3. 启动仿真和可视化
    with mujoco.viewer.launch_passive(model, data) as viewer:
        bridge.get_logger().info("MuJoCo ROS 2 Bridge 已启动")
        
        while viewer.is_running() and rclpy.ok():
            step_start = time.time()

            # --- A. 处理 ROS 消息 ---
            rclpy.spin_once(bridge, timeout_sec=0)

            # --- B. 计算 PD 控制 ---
            # 使用修正后的索引获取当前状态
            curr_qpos, curr_qvel = bridge.get_current_joint_states()
            
            error = bridge.target_angles - curr_qpos
            # ctrl 数组的索引始终与 actuator 数量一致，无需偏移
            data.ctrl[:bridge.num_actuators] = bridge.kp * error - bridge.kd * curr_qvel

            # --- C. 物理步进 ---
            mujoco.mj_step(model, data)

            # --- D. 同步界面与发布数据 ---
            if viewer.is_running():
                viewer.sync()
            bridge.publish_feedback()

            # --- E. 频率控制 ---
            elapsed = time.time() - step_start
            if model.opt.timestep > elapsed:
                time.sleep(model.opt.timestep - elapsed)

    # 4. 资源清理
    bridge.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()