def build_driver_calibration_values(
    motor_mode: str,
    old_calibs: dict[str, float],
    yaw_scale: float,
    distance_scale: float,
):
    if motor_mode == "diff_2wd":
        distance_value = old_calibs["calib_2dx"] * distance_scale
        yaw_value = old_calibs["calib_2dyaw"] * yaw_scale
        return {
            "calib_2dx": distance_value,
            "calib_2dyaw": yaw_value,
            "wheel_dis_2wd_equivalent": old_calibs["wheel_dis_2wd"] / yaw_scale,
            "uart_commands": [
                f"$calib_2dx={distance_value:.3f}",
                f"$calib_2dyaw={yaw_value:.3f}",
            ],
        }
    if motor_mode == "diff_4wd":
        distance_value = old_calibs["calib_4dx"] * distance_scale
        yaw_value = old_calibs["calib_4dyaw"] * yaw_scale
        return {
            "calib_4dx": distance_value,
            "calib_4dyaw": yaw_value,
            "wheel_dis_4wd_equivalent": old_calibs["wheel_dis_4wd"] / yaw_scale,
            "uart_commands": [
                f"$calib_4dx={distance_value:.3f}",
                f"$calib_4dyaw={yaw_value:.3f}",
            ],
        }
    distance_value = old_calibs["calib_mx"] * distance_scale
    yaw_value = old_calibs["calib_myaw"] * yaw_scale
    return {
        "calib_mx": distance_value,
        "calib_myaw": yaw_value,
        "uart_commands": [
            f"$calib_mx={distance_value:.3f}",
            f"$calib_myaw={yaw_value:.3f}",
        ],
    }
