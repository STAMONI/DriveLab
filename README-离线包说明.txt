离线包说明（2026-12-10 打包）
==============================

本 tar.gz 是 fishbot_v2_slam_ros2 工作区源码，已去掉 build/、install/、log/、.git 和
src/sherpa_onnx_ros2/models（396MB 语音模型）。

本次为了在目标机"一次建成"，给两个与导航任务无关的语音包加了 COLCON_IGNORE：
  src/sherpa_onnx_ros2/COLCON_IGNORE
  src/fishbot_ai_dialog/COLCON_IGNORE
它们需要另外 pip install sherpa-onnx，并且要 396MB 模型，跑车道任务用不到。
以后要用语音功能时：删掉这两个 COLCON_IGNORE，然后
  pip3 install sherpa-onnx
  # 再把本机 src/sherpa_onnx_ros2/models/ 整个目录拷过来
  colcon build --packages-select sherpa_onnx_ros2 fishbot_ai_dialog
