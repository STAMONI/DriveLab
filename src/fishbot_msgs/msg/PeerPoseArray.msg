# 多车位姿集合。
# 约定：每辆车只往 /peers/poses 发「自己那一条」，聚合由订阅端完成，
#       避免多车互相覆盖、也避免谁先起谁漏数据的问题。
std_msgs/Header header
    # header.frame_id 固定为 map（所有车共用同一张静态地图的坐标基准）
PeerPose[] peers