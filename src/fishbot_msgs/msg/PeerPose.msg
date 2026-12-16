# 一辆对车在统一 map 坐标系下的实时位姿。
# 用途：多车同场展示时彼此知道对方位置（后续超车 / 避让的输入）。
std_msgs/Header header
    # header.stamp  : 本节点发布这条消息的时刻（node 时钟）
    # header.frame_id: 位姿所在坐标系，固定为 map
string robot_id
    # 车辆唯一标识，如 robot1 / robot2；两端必须约定一致，不能用主机名自动猜
geometry_msgs/PoseWithCovarianceStamped pose
    # 该车 AMCL 给出的位姿；pose.header.frame_id 同样应为 map
builtin_interfaces/Time last_seen
    # 该车最近一次成功定位的时间（用于判断对车是否还在跑、是否掉定位）