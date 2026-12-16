from .fprotocol import BaseValue, DynamicStruct, FProtocolType


class RobotProto:
    laser_t_desc = [
        ("laser_s", "I", 0),
        ("laser_ms", "H", 0),
        ("point_num", "H", 0),
        ("angle_min", "f", 0.0),
        ("angle_max", "f", 0.0),
        ("angle_increment", "f", 0.0),
        ("_ranges_size", "H", 0),
        ("ranges", "H", [0] * 450),
        ("_intensities_size", "H", 0),
        ("intensities", "B", [0] * 450),
    ]
    battery_t_desc = [
        ("voltage", "H", 0),
        ("quantity", "H", 0),
        ("current", "h", 0),
        ("status", "B", 0),
    ]
    imu_t_desc = [
        ("_quaternion_size", "H", 0),
        ("quaternion", "f", [0.0] * 4),
        ("_linear_acceleration_size", "H", 0),
        ("linear_acceleration", "f", [0.0] * 3),
        ("_angular_velocity_size", "H", 0),
        ("angular_velocity", "f", [0.0] * 3),
    ]
    odometry_t_desc = [
        ("_position_size", "H", 0),
        ("position", "f", [0.0] * 3),
        ("_quaternion_size", "H", 0),
        ("quaternion", "f", [0.0] * 4),
        ("_linear_size", "H", 0),
        ("linear", "f", [0.0] * 3),
        ("_angular_size", "H", 0),
        ("angular", "f", [0.0] * 3),
        ("left_front_wheel_speed", "f", 0.0),
        ("left_back_wheel_speed", "f", 0.0),
        ("right_back_wheel_speed", "f", 0.0),
        ("right_front_wheel_speed", "f", 0.0),
    ]
    twist_t_desc = [
        ("linear_x", "f", 0.0),
        ("linear_y", "f", 0.0),
        ("angular_z", "f", 0.0),
        ("left_front_wheel_speed", "f", 0.0),
        ("left_back_wheel_speed", "f", 0.0),
        ("right_back_wheel_speed", "f", 0.0),
        ("right_front_wheel_speed", "f", 0.0),
    ]
    robot_config_t_desc = [
        ("odom_frequency", "H", 0),
        ("serial_baud", "I", 0),
        ("_comm_mode_size", "H", 16),
        ("comm_mode", "B", [0] * 16),
        ("_wifi_sta_ssid_size", "H", 33),
        ("wifi_sta_ssid", "B", [0] * 33),
        ("_wifi_sta_pass_size", "H", 64),
        ("wifi_sta_pass", "B", [0] * 64),
        ("_wifi_ap_ssid_size", "H", 33),
        ("wifi_ap_ssid", "B", [0] * 33),
        ("_wifi_ap_pass_size", "H", 64),
        ("wifi_ap_pass", "B", [0] * 64),
        ("_wifi_mode_size", "H", 16),
        ("wifi_mode", "B", [0] * 16),
        ("_wifi_ssid_size", "H", 33),
        ("wifi_ssid", "B", [0] * 33),
        ("_wifi_password_size", "H", 64),
        ("wifi_password", "B", [0] * 64),
        ("_sta_ssid_size", "H", 33),
        ("sta_ssid", "B", [0] * 33),
        ("_sta_password_size", "H", 64),
        ("sta_password", "B", [0] * 64),
        ("_ap_ssid_size", "H", 33),
        ("ap_ssid", "B", [0] * 33),
        ("_ap_password_size", "H", 64),
        ("ap_password", "B", [0] * 64),
        ("udp_camera_port", "H", 0),
        ("udp_mic_port", "H", 0),
        ("udp_spk_port", "H", 0),
        ("udp_laser_port", "H", 0),
        ("_motor_mode_size", "H", 16),
        ("motor_mode", "B", [0] * 16),
        ("pid_kp", "f", 0.0),
        ("pid_ki", "f", 0.0),
        ("pid_kd", "f", 0.0),
        ("pid_integral_up", "f", 0.0),
        ("wheel_dis_2wd", "f", 0.0),
        ("wheel_dis_4wd", "f", 0.0),
        ("wheel_dis_a", "f", 0.0),
        ("wheel_dis_b", "f", 0.0),
        ("calib_mx", "f", 0.0),
        ("calib_4dx", "f", 0.0),
        ("calib_2dx", "f", 0.0),
        ("calib_myaw", "f", 0.0),
        ("calib_4dyaw", "f", 0.0),
        ("calib_2dyaw", "f", 0.0),
        ("motor_timeout", "H", 0),
    ]

    def __init__(self):
        self.index_table = {}
        self.led = BaseValue(0, "B")
        self.index_table[0x0001] = self.led
        self.laser = DynamicStruct(self.laser_t_desc)
        self.index_table[0x0002] = self.laser
        self.battery = DynamicStruct(self.battery_t_desc)
        self.index_table[0x0003] = self.battery
        self.imu = DynamicStruct(self.imu_t_desc)
        self.index_table[0x0004] = self.imu
        self.odometry = DynamicStruct(self.odometry_t_desc)
        self.index_table[0x0005] = self.odometry
        self.twist = DynamicStruct(self.twist_t_desc)
        self.index_table[0x0006] = self.twist
        self.robot_config = DynamicStruct(self.robot_config_t_desc)
        self.index_table[0x0007] = self.robot_config

    def get_index_data(self, index):
        return self.index_table[index]

    def __setattr__(self, name, value):
        if hasattr(self, name) and isinstance(getattr(self, name), BaseValue):
            getattr(self, name).value = value
        else:
            object.__setattr__(self, name, value)

    def write_twist(self, fprotocol, packet_type, node):
        bytes_data = self.twist.to_bytes()
        fprotocol.fprotocol_write(
            node, packet_type, 0x0006, bytes_data, len(bytes_data)
        )

    def read_laser(self, fprotocol, node):
        fprotocol.fprotocol_write(
            node, FProtocolType.SERVICE_REQUEST_READ, 0x0002, [], 0
        )

    def write_robot_config(self, fprotocol, packet_type, node):
        bytes_data = self.robot_config.to_bytes()
        fprotocol.fprotocol_write(
            node, packet_type, 0x0007, bytes_data, len(bytes_data)
        )

    def read_robot_config(self, fprotocol, node):
        fprotocol.fprotocol_write(
            node, FProtocolType.SERVICE_REQUEST_READ, 0x0007, [], 0
        )
