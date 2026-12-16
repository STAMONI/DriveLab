#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""按 `make_mission.py` 生成的航点跑完整任务，并负责"进出车位 / 等红灯 / 充电"。

一个周期（cycle）长这样
----------------------
1. **出位**：从当前车位倒车到车道 → 原地转成向东。
2. **跑圈**：`navigate_through_poses` 把 349 个航点整圈跑完（红灯停、会车停、
   借道超车都写在航点里）。
3. **进位**：到车道上的对准点 → 原地转正朝北（车位方向）→ 直线开进车位。
4. **充电**：如果进的是 3 号车位（有充电座），等 `/battery` 充到目标电量再继续。

停车顺序默认按 mission.json 里的 `parking.cycle = [2, 1, 3]`：
先 2 号 → 再 1 号 → 再 3 号（等充满）→ 循环。

用法
----
python3 mission_runner.py --mission ../routes/mission.json --dry-run   # 只看计划
python3 mission_runner.py --mission ../routes/mission.json            # 实跑（无限循环）
python3 mission_runner.py --cycles 1                                  # 只跑 1 个周期
python3 mission_runner.py --start-slot 2                              # 车现在停在 2 号位

红绿灯：订阅 `/traffic_light_state`（Int32 1红 2黄 3绿）；没有识别节点时
`--light-wait` 秒后按通行处理。
电量：订阅 `/battery`（sensor_msgs/BatteryState），`--charge-to 0.98` 为满电阈值。
"""
from __future__ import annotations

import argparse
import json
import math
import random
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import NavigateThroughPoses, NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from sensor_msgs.msg import BatteryState
from std_msgs.msg import Int32, String
from tf2_ros import Buffer, TransformListener

from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters


def yaw_to_quat(yaw_deg: float):
    th = math.radians(yaw_deg)
    return math.sin(th / 2.0), math.cos(th / 2.0)


def wrap(deg: float) -> float:
    return (deg + 180.0) % 360.0 - 180.0


class MissionRunner(Node):
    def __init__(self, args) -> None:
        super().__init__("mission_runner")
        self.args = args
        data = json.loads(Path(args.mission).read_text(encoding="utf-8"))
        self.mission = data
        variants = data.get("variants")
        if variants:
            self.variants = variants
        else:                       # 兼容只有一条路径的老 JSON
            self.variants = [dict(id="v1", desc="单一路径", exit_heading="east",
                                  waypoints=data["waypoints"], lights=[], yields=[])]
        self.waypoints = self.variants[0]["waypoints"]
        self._deck = []                 # 路径牌堆：洗牌后逐张发，发完再洗
        self._last_variant = None
        self._slot_turn = 0
        self.rng = random.Random(getattr(args, "seed", None))
        self.parking = data["parking"]
        self.slots = {s["id"]: s for s in self.parking["slots"]}
        self.cycle = list(self.parking.get("cycle", [2, 1, 3]))
        self.charge_slot = self.parking.get("charge_slot", 3)
        self.yaw_north = self.parking["yaw_map"]
        self.yaw_east = round(0.0 + (self.yaw_north - 90.0), 2)
        self.lane_y = self.parking["lane_y"]

        self.light_state, self.light_stamp = None, 0.0
        self.create_subscription(Int32, "/traffic_light_state", self._on_light, 10)
        self.create_subscription(String, "/traffic_light_str", self._on_light_str, 10)
        self.odom = None
        self.create_subscription(Odometry, "/odom", self._on_odom, 20)
        self.batt = None
        self.create_subscription(BatteryState, "/battery", self._on_batt, 10)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.nav = ActionClient(self, NavigateThroughPoses, "navigate_through_poses")
        self.nav1 = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self._speed = None
        self._param_cli = None
        self.log = self.get_logger()
        self.red_logged = False

    # ------------------------------------------------------------------ #
    # 订阅
    def _on_light(self, msg: Int32) -> None:
        self.light_state, self.light_stamp = int(msg.data), time.time()

    def _on_light_str(self, msg: String) -> None:
        self.light_state = {"red": 1, "yellow": 2, "green": 3}.get(msg.data.strip().lower())
        self.light_stamp = time.time()

    def _on_odom(self, msg: Odometry) -> None:
        self.odom = msg

    def _on_batt(self, msg: BatteryState) -> None:
        self.batt = msg

    # ------------------------------------------------------------------ #
    # 基础工具
    def spin(self, sec: float) -> None:
        t0 = time.time()
        while rclpy.ok() and time.time() - t0 < sec:
            rclpy.spin_once(self, timeout_sec=0.05)

    def pose(self):
        """map→base_link 的 (x, y, yaw_deg)；拿不到返回 None。"""
        try:
            tf = self.tf_buffer.lookup_transform("map", "base_link", rclpy.time.Time())
        except Exception:                       # noqa: BLE001
            return None
        t, q = tf.transform.translation, tf.transform.rotation
        yaw = math.degrees(math.atan2(2 * (q.w * q.z + q.x * q.y),
                                      1 - 2 * (q.y * q.y + q.z * q.z)))
        return t.x, t.y, yaw

    def set_speed(self, v: float) -> None:
        """改 controller_server 的 FollowPath 限速（段内取最小 v）。"""
        if self.args.dry_run or self._speed == v:
            return
        if self._param_cli is None:
            self._param_cli = self.create_client(SetParameters,
                                                 "/controller_server/set_parameters")
        if not self._param_cli.wait_for_service(timeout_sec=2.0):
            self.log.warn("controller_server 参数服务不可用，跳过限速")
            return
        req = SetParameters.Request()
        for name in ("FollowPath.max_vel_x", "FollowPath.max_speed_xy"):
            pv = ParameterValue()
            pv.type = ParameterType.PARAMETER_DOUBLE
            pv.double_value = float(v)
            pp = Parameter()
            pp.name = name
            pp.value = pv
            req.parameters.append(pp)
        self._param_cli.call_async(req)
        self._speed = v
        self.log.info(f"限速 \u2192 {v:.2f} m/s")

    def stop(self) -> None:
        self.cmd_pub.publish(Twist())
        self.spin(0.2)

    def rotate_to(self, yaw_deg: float, tol: float = 2.5, timeout: float = 25.0) -> bool:
        """原地转到目标航向。"""
        self.log.info(f"    原地转向 → {yaw_deg:.0f}°")
        if self.args.dry_run:
            return True
        t0 = time.time()
        while rclpy.ok() and time.time() - t0 < timeout:
            p = self.pose()
            if p is None:
                self.spin(0.1)
                continue
            err = wrap(yaw_deg - p[2])
            if abs(err) < tol:
                self.stop()
                return True
            w = max(-0.55, min(0.55, math.radians(err) * 2.2))
            cmd = Twist()
            cmd.angular.z = w
            self.cmd_pub.publish(cmd)
            time.sleep(0.05)
        self.stop()
        self.log.warn(f"    转向超时（目标 {yaw_deg:.0f}°）")
        return False

    def drive(self, v: float, stop_cond, timeout: float = 30.0,
              hold_yaw: float | None = None) -> bool:
        """以恒定 v 直行，直到 stop_cond(x,y,yaw) 为真。hold_yaw 给定时保持航向。"""
        if self.args.dry_run:
            self.log.info(f"    [dry-run] 直行 v={v:.2f}")
            return True
        t0 = time.time()
        while rclpy.ok() and time.time() - t0 < timeout:
            p = self.pose()
            if p is None:
                self.spin(0.1)
                continue
            if stop_cond(*p):
                self.stop()
                return True
            w = 0.0
            if hold_yaw is not None:
                w = max(-0.4, min(0.4, math.radians(wrap(hold_yaw - p[2])) * 1.8))
            cmd = Twist()
            cmd.linear.x = v
            cmd.angular.z = w
            self.cmd_pub.publish(cmd)
            time.sleep(0.05)
        self.stop()
        self.log.warn(f"    直行超时（v={v:.2f}）")
        return False

    def drive_odom(self, v: float, dist: float, timeout: float = 30.0) -> bool:
        """按里程计直线行进 dist 米（正=前进，负=后退），航向用里程计 yaw 保持。

        最后进出车位（0.7 m）用它，而不是 map 里的 AMCL 位姿——AMCL 有 ±5~10 cm 抖动，
        短距离直行的相对精度反而更高。
        """
        self.log.info(f"    里程计直行 {dist:+.2f} m  v={v:+.2f}")
        if self.args.dry_run:
            return True
        self.spin(0.2)
        if self.odom is None:
            self.log.error("  拿不到 /odom")
            return False
        o = self.odom.pose.pose
        x0, y0 = o.position.x, o.position.y
        q = o.orientation
        yaw0 = math.degrees(math.atan2(2 * (q.w * q.z + q.x * q.y),
                                       1 - 2 * (q.y * q.y + q.z * q.z)))
        travelled, t0 = 0.0, time.time()
        while rclpy.ok() and time.time() - t0 < timeout:
            if self.odom is None:
                break
            o = self.odom.pose.pose
            travelled = math.hypot(o.position.x - x0, o.position.y - y0)
            if travelled >= abs(dist):
                break
            q = o.orientation
            yaw = math.degrees(math.atan2(2 * (q.w * q.z + q.x * q.y),
                                          1 - 2 * (q.y * q.y + q.z * q.z)))
            w = max(-0.25, min(0.25, math.radians(wrap(yaw0 - yaw)) * 1.6))
            cmd = Twist()
            cmd.linear.x = v
            cmd.angular.z = w
            self.cmd_pub.publish(cmd)
            time.sleep(0.05)
        self.stop()
        self.log.info(f"    里程计走实际 {travelled:.2f} m")
        return travelled >= abs(dist) * 0.85

    # ------------------------------------------------------------------ #
    # Nav2 封装
    def uturn(self, run_m: float) -> None:
        """原地掉头：转 180° → 按新朝向走 run_m → 再转回原朝向，继续原路线。"""
        p = self.pose()
        yaw0 = p[2] if p else self.yaw_east
        yaw1 = wrap(yaw0 + 180.0)
        self.log.info(f"  原地掉头：{yaw0:.0f}° → {yaw1:.0f}°")
        self.rotate_to(yaw1, tol=3.0, timeout=45.0)
        if run_m > 0:
            self.log.info(f"  掉头后按新朝向走 {run_m:.2f} m（原路返回一段）")
            self.drive_odom(abs(self.args.dock_speed) * 2.0, run_m, timeout=25.0)
        self.log.info(f"  再掉头回原朝向 {yaw0:.0f}°，继续原路线")
        self.rotate_to(yaw0, tol=3.0, timeout=45.0)

    def nav_through(self, wps, timeout: float) -> bool:
        if self.args.dry_run:
            self.log.info(f"    [dry-run] 发 {len(wps)} 个航点")
            return True
        if not self.nav.wait_for_server(timeout_sec=20.0):
            self.log.error("navigate_through_poses 不可用")
            return False
        goal = NavigateThroughPoses.Goal()
        for w in wps:
            ps = PoseStamped()
            ps.header.frame_id = "map"
            ps.header.stamp = self.get_clock().now().to_msg()
            ps.pose.position.x = w["map_x"]
            ps.pose.position.y = w["map_y"]
            z, wq = yaw_to_quat(w["map_yaw"])
            ps.pose.orientation.z = z
            ps.pose.orientation.w = wq
            goal.poses.append(ps)
        fut = self.nav.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=10.0)
        gh = fut.result()
        if gh is None or not gh.accepted:
            self.log.error("航点目标被拒绝")
            return False
        res = gh.get_result_async()
        t0 = time.time()
        while rclpy.ok() and not res.done():
            self.spin(1.0)
            if time.time() - t0 > timeout:
                self.log.error("航点超时，取消")
                gh.cancel_goal_async()
                return False
        ok = res.done() and res.result().status == 4
        if not ok:
            self.log.error(f"航点结果 status={res.result().status if res.done() else None}")
        return ok

    def nav_pose(self, x: float, y: float, yaw_deg: float, timeout: float = 120.0) -> bool:
        if self.args.dry_run:
            self.log.info(f"    [dry-run] 单车位到点 ({x:.2f},{y:.2f},{yaw_deg:.0f}°)")
            return True
        if not self.nav1.wait_for_server(timeout_sec=20.0):
            self.log.error("navigate_to_pose 不可用")
            return False
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = "map"
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = x
        goal.pose.pose.position.y = y
        z, wq = yaw_to_quat(yaw_deg)
        goal.pose.pose.orientation.z = z
        goal.pose.pose.orientation.w = wq
        fut = self.nav1.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=10.0)
        gh = fut.result()
        if gh is None or not gh.accepted:
            self.log.error("单车位目标被拒绝")
            return False
        res = gh.get_result_async()
        t0 = time.time()
        while rclpy.ok() and not res.done():
            self.spin(0.5)
            if time.time() - t0 > timeout:
                gh.cancel_goal_async()
                return False
        return res.done() and res.result().status == 4

    # ------------------------------------------------------------------ #
    # 车位动作
    def dock(self, slot_id: int) -> bool:
        s = self.slots[slot_id]
        lx, ly = s["lane_map"]
        mx, my = s["map"]
        self.log.info(f"==== 进位：{slot_id} 号车位 到点({lx:.2f},{ly:.2f}) → 车位({mx:.2f},{my:.2f})")
        # 1) 先到车位正南方的车道对准点（朝向已是朝北，减少原地转向）
        if not self.nav_pose(lx, ly, self.yaw_north):
            self.log.error("  到对准点失败")
            return False
        # 2) 转正
        self.rotate_to(self.yaw_north)
        # 3) 直线开进车位（0.7 m，用里程计保证直线与深度）
        depth = round(self.parking["slot_y"] - self.parking["lane_y"] - 0.03, 2)
        ok = self.drive_odom(self.args.dock_speed, depth,
                             timeout=self.args.dock_timeout)
        p = self.pose()
        self.log.info(f"  进位完成 {p}  目标 y={my:.2f}  ok={ok}")
        return ok

    def undock(self, slot_id: int, yaw_exit: float | None = None) -> bool:
        s = self.slots[slot_id]
        lx, ly = s["lane_map"]
        self.log.info(f"==== 出位：{slot_id} 号车位")
        # 1) 倒车到车道上
        depth = round(self.parking["slot_y"] - self.parking["lane_y"] + 0.02, 2)
        ok = self.drive_odom(-abs(self.args.dock_speed), depth,
                             timeout=self.args.dock_timeout)
        # 2) 直接转成这条路径的出口朝向（v1 向东、v2/v3 向西），少转一次 180°
        self.rotate_to(self.yaw_east if yaw_exit is None else yaw_exit)
        p = self.pose()
        self.log.info(f"  出位完成 {p}  ok={ok}")
        return ok

    # ------------------------------------------------------------------ #
    # 行为
    def wait_light(self) -> None:
        self.log.info("  停止线：等红绿灯")
        t0 = time.time()
        while rclpy.ok():
            self.spin(0.1)
            fresh = time.time() - self.light_stamp < 2.0
            if fresh and self.light_state in (2, 3):
                self.log.info(f"  灯={self.light_state} → 通行")
                return
            if fresh and self.light_state == 1 and not self.red_logged:
                self.log.info("  红灯 → 停车等待")
                self.red_logged = True
            if not fresh and time.time() - t0 > self.args.light_wait:
                self.log.warn(f"  {self.args.light_wait:.0f}s 无灯数据 → 按通行处理")
                return

    def wait_charge(self) -> None:
        target = self.args.charge_to
        self.log.info(f"  充电中：等电量 ≥ {target*100:.0f}%")
        t0 = time.time()
        while rclpy.ok():
            self.spin(1.0)
            if self.batt is None:
                if time.time() - t0 > 10:
                    self.log.warn("  没有 /battery 数据，跳过充电等待")
                    return
                continue
            pct = self.batt.percentage
            if (time.time() - t0) % 10 < 1.2:
                self.log.info(f"  电量 {pct*100:.0f}%  {self.batt.voltage:.2f} V  "
                              f"{self.batt.current:+.2f} A")
            if pct >= target:
                self.log.info(f"  充满（{pct*100:.0f}%）→ 继续")
                return
            if time.time() - t0 > self.args.charge_timeout:
                self.log.warn("  充电超时 → 继续")
                return

    # ------------------------------------------------------------------ #
    def choose_variant(self) -> dict:
        """按 --variant 选路径。

        random（默认）= 把 5 条路径洗成一叠牌，每圈抽一张，抽完再洗
        （不会连着两周同一条，看起来也不是固定顺序）。
        """
        want = getattr(self.args, "variant", "random")
        if want not in ("random", "", None):
            for v in self.variants:
                if v["id"] == want:
                    return v
            self.log.warn(f"没有 {want} 这条路径，改为随机")
        if not self._deck:
            self._deck = [v["id"] for v in self.variants]
            self.rng.shuffle(self._deck)
            if len(self._deck) > 1 and self._deck[0] == self._last_variant:
                self._deck.append(self._deck.pop(0))      # 别跟上一条撞
            self.log.info(f"洗牌：本轮出牌顺序 {self._deck}")
        vid = self._deck.pop(0)
        self._last_variant = vid
        for v in self.variants:
            if v["id"] == vid:
                return v
        return self.variants[0]

    def pick_slot(self, cur: int) -> int:
        """下一圈停哪个车位：random 随机（不跟当前位重复），cycle 轮转。"""
        order = getattr(self.args, "slot_order", "random")
        if order == "cycle":
            slots = list(self.cycle)
            i = slots.index(cur) if cur in slots else -1
            self._slot_turn += 1
            return slots[(i + 1) % len(slots)]
        cands = [x for x in (1, 2, 3) if x != cur and x != self.charge_slot]
        if not cands:                      # 只有一个非充电位时退回任意其它位
            cands = [x for x in (1, 2, 3) if x != cur] or [cur]
        return int(self.rng.choice(cands))

    def lap_waypoints(self, variant: dict) -> list:
        """裁掉"车身后"的那几个航点。

        三条路径都从 TD（x=4.20）出发，而车停在某个车位上（x=4.23~4.93），
        出口方向可能是"车已经在起点以东"，这里沿路径起始方向投影，
        把落在身后的前导航点跳过，避免一开跑就倒 0.7 m。
        """
        wps = variant["waypoints"]
        p = self.pose()
        if p is None or len(wps) < 3:
            return list(wps)
        cx, cy = p[0], p[1]
        dx = wps[1]["map_x"] - wps[0]["map_x"]
        dy = wps[1]["map_y"] - wps[0]["map_y"]
        n = math.hypot(dx, dy) or 1.0
        dx, dy = dx / n, dy / n
        skip = 0
        while skip < len(wps) - 2:
            w = wps[skip]
            if (w["map_x"] - cx) * dx + (w["map_y"] - cy) * dy >= -0.05:
                break
            skip += 1
        return list(wps[skip:])

    def run_lap(self, variant: dict) -> bool:
        east = variant.get("exit_heading", "east") == "east"
        wps = self.lap_waypoints(variant)
        self.log.info(f"==== 跑圈 [{variant['id']}] {variant.get('desc','')}："
                      f"{len(wps)} 个航点，出口 {'向东' if east else '向西'}")
        # 分段：遇到 light / dwell 就断开，中间插入停车行为
        chunks, cur = [], []
        for w in wps:
            cur.append(w)
            if w.get("kind") in ("light", "uturn") or (w.get("dwell") or 0) > 0:
                chunks.append(cur)
                cur = []
        if cur:
            chunks.append(cur)
        n_s = sum(1 for w in wps if w.get("kind") == "scurve")
        n_u = sum(1 for w in wps if w.get("kind") == "uturn")
        self.log.info(f"  分 {len(chunks)} 段；S 弯 {n_s} 点，原地掉头 {n_u} 处")
        for i, chunk in enumerate(chunks):
            self.set_speed(min(w.get("v", 0.15) for w in chunk))
            self.log.info(f"  段 {i+1}/{len(chunks)}：{len(chunk)} 点 "
                          f"leg={chunk[0]['leg']}→{chunk[-1]['leg']}")
            if not self.nav_through(chunk, self.args.seg_timeout):
                return False
            last = chunk[-1]
            if last.get("kind") == "light":
                self.wait_light()
                self.red_logged = False
            if last.get("kind") == "uturn":
                self.wait_light()
                self.red_logged = False
                self.uturn(float(last.get("uturn_run", 1.0)))
            if (last.get("dwell") or 0) > 0:
                self.log.info(f"  会车/让行：停 {last['dwell']:.1f}s")
                self.spin(last["dwell"])
        return True

    def run_cycle(self) -> None:
        cur = int(self.args.start_slot)
        n = 0
        total = self.args.cycles
        while rclpy.ok() and (total <= 0 or n < total):
            last_lap = total > 0 and n == total - 1
            variant = self.choose_variant()
            nxt = self.charge_slot if last_lap else self.pick_slot(cur)
            tag = "（最后一圈：回充电位）" if last_lap else ""
            self.log.info(f"######## 周期 {n+1}{tag}：{cur} 号位 → 跑圈[{variant['id']} "
                          f"{variant.get('desc','')}] → {nxt} 号位")
            east = variant.get("exit_heading", "east") == "east"
            yaw_exit = self.yaw_east if east else round(self.yaw_east + 180.0, 2)
            if not self.undock(cur, yaw_exit):
                self.log.error("出位失败，中止")
                return
            if not self.run_lap(variant):
                self.log.error("跑圈失败，中止")
                return
            if not self.dock(nxt):
                self.log.error("进位失败，中止")
                return
            if nxt == self.charge_slot:
                if last_lap:
                    self.wait_charge()
                else:
                    self.log.info("顺路停在充电位（不是最后一圈，不充电）")
            cur = nxt
            n += 1
        self.log.info("任务结束 ✅")


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--mission", default="../routes/mission.json")
    ap.add_argument("--start-slot", type=int, default=2, choices=[1, 2, 3],
                    help="车现在停在哪个车位（默认 2）")
    ap.add_argument("--cycles", type=int, default=5,
                    help="跑几个周期（默认 5；最后一圈固定回充电位）")
    ap.add_argument("--slot-order", default="random", choices=["random", "cycle"],
                    help="车位的走法：random 随机（默认）/ cycle 按 2→1→3 轮转")
    ap.add_argument("--variant", default="random",
                    help="跑哪条路径：random（每圈随机，默认）/ v1 / v2 / v3")
    ap.add_argument("--seed", type=int, default=None, help="随机种子（复现用）")
    ap.add_argument("--dry-run", action="store_true")
    ap.add_argument("--light-wait", type=float, default=10.0)
    ap.add_argument("--charge-to", type=float, default=0.98)
    ap.add_argument("--charge-timeout", type=float, default=7200.0)
    ap.add_argument("--seg-timeout", type=float, default=400.0)
    ap.add_argument("--dock-speed", type=float, default=0.045)
    ap.add_argument("--dock-timeout", type=float, default=30.0)
    args, _ = ap.parse_known_args()

    rclpy.init()
    node = MissionRunner(args)
    try:
        node.run_cycle()
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()