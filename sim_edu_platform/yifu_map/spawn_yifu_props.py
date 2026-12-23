#!/usr/bin/env python3
"""
逸夫楼 15x CARLA 3D 场景环境设置（零 world.debug 泛光）：
  1. 晴朗柔光正午天气（无眩光、无雾）。
  2. 将桥接保活用的 hero 锚点车静置到镜头视野外（x=-80 地面延伸区），画面中只留三台展示设备。
"""

import carla


def main():
    client = carla.Client("127.0.0.1", 2000)
    client.set_timeout(8.0)
    world = client.get_world()
    try:
        world.wait_for_tick(5.0)
    except Exception:
        pass

    weather = carla.WeatherParameters(
        cloudiness=22.0,
        precipitation=0.0,
        precipitation_deposits=0.0,
        wind_intensity=5.0,
        sun_azimuth_angle=165.0,
        sun_altitude_angle=62.0,
        fog_density=0.0,
        fog_distance=1000.0,
        wetness=0.0,
    )
    world.set_weather(weather)

    moved_hero = False
    for a in world.get_actors():
        if a.type_id.startswith("vehicle.") and a.attributes.get("role_name") == "hero":
            try:
                a.set_simulate_physics(False)
                a.set_transform(carla.Transform(carla.Location(x=-80.0, y=-35.0, z=0.10), carla.Rotation(yaw=0.0)))
                moved_hero = True
            except Exception:
                pass

    print(f"[spawn_yifu_props] Clean daylight weather set; moved_hero={moved_hero} (0 world.debug glare).")


if __name__ == "__main__":
    main()
