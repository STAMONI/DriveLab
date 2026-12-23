#!/usr/bin/env python3
"""
CARLA 1.0 三机 3D 虚实同步代理 + 逸夫楼高空俯视相机服务

功能：
  1. 以 20 Hz 轮询 DriveCore (:8099) 的 GET /api/real_cars
  2. 在 CARLA 逸夫楼 15x 场景中生成并同步 3 台独立代理角色：
     - rc_car   -> 红色越野 SUV (vehicle.nissan.patrol, RGB 215,32,32)
     - ros_car  -> 蓝色紧凑车   (vehicle.mini.cooper,   RGB 32,165,245)
     - duck_bot -> 明黄小型代步 (vehicle.vespa.zx125,   RGB 250,204,21)
     关闭物理碰撞（set_simulate_physics(False)），平滑跟随 2D 坐标与拱桥三维高程。
  3. 在逸夫楼上空挂载 1280x720 高空斜俯视 RGB 相机，在 :18085/camera 提供 MJPEG 流。
"""

import argparse
import io
import json
import math
import signal
import sys
import threading
import time
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import carla
import numpy as np

try:
    import cv2
    HAS_CV2 = True
except ImportError:
    HAS_CV2 = False
    from PIL import Image


ROLE_PREFIX = "yifu_fleet_"
ENTITY_SPECS = {
    "rc_car": {
        "bps": ["vehicle.nissan.patrol", "vehicle.ue4.ford.mustang", "vehicle.tesla.model3"],
        "color": "215,32,32",
        "z_off": 0.06,
    },
    "ros_car": {
        "bps": ["vehicle.mini.cooper", "vehicle.ue4.audi.tt", "vehicle.tesla.model3"],
        "color": "32,165,245",
        "z_off": 0.06,
    },
    "duck_bot": {
        "bps": ["walker.pedestrian.0048", "walker.pedestrian.0021", "walker.pedestrian.0047"],
        "color": "",
        "z_off": 0.94,
    },
}

FRAME_COND = threading.Condition()
LATEST_JPEG = None
FRAME_SEQ = 0
LATEST_TS = 0.0
AR_OVERLAY_BGR = None
AR_OVERLAY_ALPHA = None
CAM_PROJ_PARAMS = None  # (inv_mat, focal, cx, cy, width, height)
ACTOR_CUTOUTS_LOCK = threading.Lock()
ACTOR_CUTOUT_POLYS = []  # list of Nx2 int32 convex hulls in image coords


def project_carla_pts(pts_carla, proj_params):
    inv_mat, focal, cx, cy, width, height = proj_params
    out = []
    for px, py, pz in pts_carla:
        v = inv_mat @ np.array([px, py, pz, 1.0], dtype=np.float64)
        if v[0] <= 0.5:
            return None
        u = cx + focal * (v[1] / v[0])
        vv = cy - focal * (v[2] / v[0])
        out.append([int(round(u)), int(round(vv))])
    return np.array(out, dtype=np.int32)


def build_ar_ground_overlay(cam_tf: carla.Transform, width: int, height: int, fov_deg: float):
    """使用 CARLA 相机精确内外参预计算 3D 透视功能区地面贴层（零 UE5 泛光，<0.5ms/帧）。"""
    global CAM_PROJ_PARAMS
    if not HAS_CV2:
        return None, None
    focal = width / (2.0 * math.tan(math.radians(fov_deg) / 2.0))
    cx, cy = width * 0.5, height * 0.5
    inv_mat = np.array(cam_tf.get_inverse_matrix(), dtype=np.float64)
    CAM_PROJ_PARAMS = (inv_mat, focal, cx, cy, width, height)

    def proj(pts_3d):
        return project_carla_pts([(mx, -my, z) for mx, my, z in pts_3d], CAM_PROJ_PARAMS)

    bgr = np.zeros((height, width, 3), dtype=np.uint8)
    alpha = np.zeros((height, width), dtype=np.float32)

    def paint_poly(pts_3d, fill_bgr, border_bgr, fill_a=0.58, border_th=2):
        p2 = proj(pts_3d)
        if p2 is None:
            return
        mask = np.zeros((height, width), dtype=np.uint8)
        cv2.fillPoly(mask, [p2], 255)
        bgr[mask > 0] = fill_bgr
        alpha[mask > 0] = np.maximum(alpha[mask > 0], fill_a)
        if border_bgr is not None and border_th > 0:
            bmask = np.zeros((height, width), dtype=np.uint8)
            cv2.polylines(bmask, [p2], True, 255, border_th, cv2.LINE_AA)
            bgr[bmask > 0] = border_bgr
            alpha[bmask > 0] = 0.90

    def paint_line(pts_3d, line_bgr, th=2, closed=False, line_a=0.90):
        p2 = proj(pts_3d)
        if p2 is None:
            return
        lmask = np.zeros((height, width), dtype=np.uint8)
        cv2.polylines(lmask, [p2], closed, 255, th, cv2.LINE_AA)
        bgr[lmask > 0] = line_bgr
        alpha[lmask > 0] = np.maximum(alpha[lmask > 0], line_a)

    # BGR 配色（柔和耐看，与 2D 逸夫楼地图一致）
    BLUE_FILL = (232, 198, 150)     # 清透冰蓝
    BLUE_BDR  = (248, 236, 215)
    TURF_FILL = (62, 168, 52)       # 足球场翠绿
    WHITE_LN  = (245, 248, 250)
    WOOD_FILL = (96, 154, 206)      # 暖木色拱桥
    WOOD_BDR  = (68, 114, 166)
    PARK_FILL = (62, 52, 44)        # 停车位深板岩灰
    GOLD_FILL = (48, 162, 224)      # 充电位金色
    GOLD_BDR  = (64, 214, 252)

    # 1) 功能区色块（越野场地 / 取货点 / 送货点 A & B / 交互区）
    paint_poly([(14.8, 13.5, 0.04), (32.8, 13.5, 0.04), (32.8, 31.5, 0.04), (14.8, 31.5, 0.04)], BLUE_FILL, BLUE_BDR, 0.62, 2)
    paint_poly([(81.2, 13.5, 0.04), (99.2, 13.5, 0.04), (99.2, 31.5, 0.04), (81.2, 31.5, 0.04)], BLUE_FILL, BLUE_BDR, 0.62, 2)
    paint_poly([(16.0, 47.0, 0.04), (33.8, 47.0, 0.04), (33.8, 52.8, 0.04), (16.0, 52.8, 0.04)], BLUE_FILL, BLUE_BDR, 0.65, 2)
    paint_poly([(80.2, 47.0, 0.04), (98.0, 47.0, 0.04), (98.0, 52.8, 0.04), (80.2, 52.8, 0.04)], BLUE_FILL, BLUE_BDR, 0.65, 2)
    paint_poly([(48.0, 1.5, 0.04), (66.0, 1.5, 0.04), (66.0, 12.2, 0.04), (48.0, 12.2, 0.04)], BLUE_FILL, BLUE_BDR, 0.65, 2)

    # 2) 足球场（翠绿草坪 + 白色球场标线）
    fx0, fx1, fy0, fy1 = 48.0, 66.0, 14.0, 29.5
    paint_poly([(fx0, fy0, 0.04), (fx1, fy0, 0.04), (fx1, fy1, 0.04), (fx0, fy1, 0.04)], TURF_FILL, WHITE_LN, 0.72, 2)
    fmx, fmy = (fx0 + fx1) * 0.5, (fy0 + fy1) * 0.5
    paint_line([(fmx, fy0, 0.05), (fmx, fy1, 0.05)], WHITE_LN, 2)
    circ = [(fmx + 2.6 * math.cos(2 * math.pi * k / 24), fmy + 2.6 * math.sin(2 * math.pi * k / 24), 0.05) for k in range(25)]
    paint_line(circ, WHITE_LN, 2)
    paint_line([(fx0, fmy - 3.6, 0.05), (fx0 + 3.0, fmy - 3.6, 0.05), (fx0 + 3.0, fmy + 3.6, 0.05), (fx0, fmy + 3.6, 0.05)], WHITE_LN, 2)
    paint_line([(fx1, fmy - 3.6, 0.05), (fx1 - 3.0, fmy - 3.6, 0.05), (fx1 - 3.0, fmy + 3.6, 0.05), (fx1, fmy + 3.6, 0.05)], WHITE_LN, 2)

    # 3) 三维拱桥木色桥面（按精确 +1.25m 拱形曲线分段贴合）
    bx0, bx1, by0, by1 = 48.75, 65.25, 36.2, 43.3
    L = bx1 - bx0
    segs = 14
    for i in range(segs):
        xa = bx0 + L * i / segs
        xb = bx0 + L * (i + 1) / segs
        za = 1.25 * 0.5 * (1.0 - math.cos(2.0 * math.pi * (xa - bx0) / L)) + 0.03
        zb = 1.25 * 0.5 * (1.0 - math.cos(2.0 * math.pi * (xb - bx0) / L)) + 0.03
        paint_poly([(xa, by0, za), (xb, by0, zb), (xb, by1, zb), (xa, by1, za)], WOOD_FILL, None, 0.45, 0)
    edge_s = [(bx0 + L * i / segs, by0, 1.25 * 0.5 * (1.0 - math.cos(2.0 * math.pi * i / segs)) + 0.05) for i in range(segs + 1)]
    edge_n = [(bx0 + L * i / segs, by1, 1.25 * 0.5 * (1.0 - math.cos(2.0 * math.pi * i / segs)) + 0.05) for i in range(segs + 1)]
    paint_line(edge_s, WOOD_BDR, 2)
    paint_line(edge_n, WOOD_BDR, 2)

    # 4) 北侧 6 个停车位 + 醒目金色充电位
    py0, py1 = 66.2, 74.2
    paint_poly([(22.0, py0, 0.05), (36.5, py0, 0.05), (36.5, py1, 0.05), (22.0, py1, 0.05)], PARK_FILL, WHITE_LN, 0.55, 2)
    paint_poly([(40.5, py0, 0.05), (49.5, py0, 0.05), (53.0, py1, 0.05), (44.0, py1, 0.05)], PARK_FILL, WHITE_LN, 0.55, 2)
    paint_poly([(50.5, py0, 0.05), (59.5, py0, 0.05), (63.0, py1, 0.05), (54.0, py1, 0.05)], PARK_FILL, WHITE_LN, 0.55, 2)
    paint_poly([(66.0, py0, 0.05), (73.0, py0, 0.05), (73.0, py1, 0.05), (66.0, py1, 0.05)], PARK_FILL, WHITE_LN, 0.55, 2)
    paint_poly([(73.8, py0, 0.05), (80.8, py0, 0.05), (80.8, py1, 0.05), (73.8, py1, 0.05)], GOLD_FILL, GOLD_BDR, 0.58, 3)
    paint_line([(77.8, py1 - 1.3, 0.06), (76.2, (py0 + py1) * 0.5 + 0.3, 0.06), (77.6, (py0 + py1) * 0.5 + 0.3, 0.06), (76.4, py0 + 1.3, 0.06)], WHITE_LN, 2)
    paint_poly([(81.6, py0, 0.05), (88.6, py0, 0.05), (88.6, py1, 0.05), (81.6, py1, 0.05)], PARK_FILL, WHITE_LN, 0.55, 2)

    a256 = np.clip(np.round(alpha * 256.0), 0, 256).astype(np.uint16)
    premul = bgr.astype(np.uint16) * a256[:, :, None]
    return premul, a256


def bridge_z_and_pitch(map_x: float, map_y: float, yaw_rad: float):
    """计算逸夫楼 15x 拱桥精确三维高程与俯仰角（x∈[48.75, 65.25], y∈[35.0, 44.5]）。"""
    if 48.75 <= map_x <= 65.25 and 35.0 <= map_y <= 44.5:
        L = 16.5
        s = map_x - 48.75
        z = 1.25 * 0.5 * (1.0 - math.cos(2.0 * math.pi * s / L))
        dz_dx = 1.25 * (math.pi / L) * math.sin(2.0 * math.pi * s / L)
        pitch_deg = math.degrees(math.atan(dz_dx * math.cos(yaw_rad)))
        return z, pitch_deg
    return 0.0, 0.0


def encode_jpeg(image: carla.Image, quality: int = 80) -> bytes:
    arr = np.frombuffer(image.raw_data, dtype=np.uint8).reshape((image.height, image.width, 4))
    if HAS_CV2:
        bgr = arr[:, :, :3].copy()
        if AR_OVERLAY_BGR is not None and AR_OVERLAY_ALPHA is not None:
            with ACTOR_CUTOUTS_LOCK:
                polys = list(ACTOR_CUTOUT_POLYS)
            a256 = AR_OVERLAY_ALPHA
            mask = (a256 > 0)
            if polys:
                m_u8 = mask.view(np.uint8)
                for hull in polys:
                    cv2.fillConvexPoly(m_u8, hull, 0)
            inv_a = (256 - a256[mask])[:, None]
            bgr[mask] = ((bgr[mask].astype(np.uint16) * inv_a + AR_OVERLAY_BGR[mask]) >> 8).astype(np.uint8)
        ok, buf = cv2.imencode(".jpg", bgr, [int(cv2.IMWRITE_JPEG_QUALITY), int(quality)])
        return buf.tobytes() if ok else b""
    rgb = arr[:, :, 2::-1]
    out = io.BytesIO()
    Image.fromarray(rgb).save(out, format="JPEG", quality=int(quality))
    return out.getvalue()


class MjpegHandler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.0"

    def log_message(self, fmt, *args):
        pass

    def do_GET(self):
        if self.path.startswith("/healthz"):
            with FRAME_COND:
                age = round(time.time() - LATEST_TS, 2) if LATEST_TS else -1.0
                has_frame = LATEST_JPEG is not None
            body = json.dumps({"ok": has_frame, "age_s": age}).encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
            return

        if not self.path.startswith("/camera"):
            self.send_error(404)
            return

        self.send_response(200)
        self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
        self.send_header("Cache-Control", "no-store, no-cache, must-revalidate")
        self.send_header("Pragma", "no-cache")
        self.end_headers()

        last_seq = 0
        try:
            while True:
                with FRAME_COND:
                    if FRAME_SEQ == last_seq:
                        FRAME_COND.wait(timeout=0.5)
                    jpg = LATEST_JPEG
                    seq = FRAME_SEQ
                if jpg and seq != last_seq:
                    last_seq = seq
                    header = (
                        b"--frame\r\n"
                        b"Content-Type: image/jpeg\r\n"
                        + f"Content-Length: {len(jpg)}\r\n\r\n".encode("ascii")
                    )
                    self.wfile.write(header + jpg + b"\r\n")
                    self.wfile.flush()
        except Exception:
            pass


def main():
    parser = argparse.ArgumentParser(description="CARLA 1.0 三机 3D 同步代理与俯视相机")
    parser.add_argument("--carla-host", default="127.0.0.1")
    parser.add_argument("--carla-port", type=int, default=2000)
    parser.add_argument("--api", default="http://127.0.0.1:8099/api/real_cars")
    parser.add_argument("--cam-port", type=int, default=18085)
    parser.add_argument("--width", type=int, default=960)
    parser.add_argument("--height", type=int, default=540)
    parser.add_argument("--quality", type=int, default=68)
    args = parser.parse_args()

    stop_evt = threading.Event()
    def _on_sig(signum, frame):
        stop_evt.set()
    signal.signal(signal.SIGINT, _on_sig)
    signal.signal(signal.SIGTERM, _on_sig)

    client = carla.Client(args.carla_host, args.carla_port)
    client.set_timeout(8.0)
    world = client.get_world()
    try:
        world.wait_for_tick(5.0)
    except Exception:
        pass
    bp_lib = world.get_blueprint_library()

    # Clean up any stale fleet actors / overview camera from previous runs
    for actor in world.get_actors():
        rn = actor.attributes.get("role_name", "")
        if rn.startswith(ROLE_PREFIX):
            try:
                actor.destroy()
            except Exception:
                pass

    # Spawn elevated angled overview RGB camera framing entire 108m x 60m Yifu Hall arena
    cam_bp = bp_lib.find("sensor.camera.rgb")
    cam_bp.set_attribute("image_size_x", str(args.width))
    cam_bp.set_attribute("image_size_y", str(args.height))
    cam_bp.set_attribute("fov", "76")
    cam_bp.set_attribute("sensor_tick", "0.0")
    if cam_bp.has_attribute("bloom_intensity"):
        cam_bp.set_attribute("bloom_intensity", "0.0")
    if cam_bp.has_attribute("exposure_mode"):
        cam_bp.set_attribute("exposure_mode", "manual")
    if cam_bp.has_attribute("exposure_compensation"):
        cam_bp.set_attribute("exposure_compensation", "0.0")
    if cam_bp.has_attribute("role_name"):
        cam_bp.set_attribute("role_name", ROLE_PREFIX + "overview_cam")
    cam_tf = carla.Transform(
        carla.Location(x=57.0, y=22.0, z=44.5),
        carla.Rotation(pitch=-41.5, yaw=-90.0, roll=0.0),
    )
    global AR_OVERLAY_BGR, AR_OVERLAY_ALPHA
    AR_OVERLAY_BGR, AR_OVERLAY_ALPHA = build_ar_ground_overlay(cam_tf, args.width, args.height, 76.0)
    cam_actor = world.spawn_actor(cam_bp, cam_tf)

    # 确保桥接保活的 hero 车移到镜头外（不出现在 3D 画面里）
    for actor in world.get_actors():
        if actor.type_id.startswith("vehicle.") and actor.attributes.get("role_name") == "hero":
            try:
                actor.set_simulate_physics(False)
                actor.set_transform(carla.Transform(carla.Location(x=-80.0, y=-35.0, z=0.10), carla.Rotation(yaw=0.0)))
            except Exception:
                pass

    def _on_img(img):
        global LATEST_JPEG, LATEST_TS, FRAME_SEQ
        jpg = encode_jpeg(img, quality=args.quality)
        if jpg:
            with FRAME_COND:
                LATEST_JPEG = jpg
                LATEST_TS = time.time()
                FRAME_SEQ += 1
                FRAME_COND.notify_all()

    cam_actor.listen(_on_img)

    httpd = ThreadingHTTPServer(("127.0.0.1", args.cam_port), MjpegHandler)
    threading.Thread(target=httpd.serve_forever, daemon=True).start()
    print(f"[carla_fleet_sync] Overview camera live on http://127.0.0.1:{args.cam_port}/camera", flush=True)

    actors = {}  # cid -> carla.Actor
    disp_state = {}  # cid -> [x, y, yaw]
    latest_lock = threading.Lock()
    latest_cars = []

    def _poll_api_loop():
        nonlocal latest_cars
        while not stop_evt.is_set():
            try:
                with urllib.request.urlopen(args.api, timeout=0.4) as resp:
                    data = json.loads(resp.read().decode("utf-8", errors="replace"))
                with latest_lock:
                    latest_cars = data.get("cars") or []
            except Exception:
                pass
            stop_evt.wait(0.03)

    threading.Thread(target=_poll_api_loop, daemon=True).start()

    def _spawn_proxy(cid: str, tf: carla.Transform):
        spec = ENTITY_SPECS.get(cid, ENTITY_SPECS["ros_car"])
        bp = None
        for bname in spec["bps"]:
            try:
                bp = bp_lib.find(bname)
                break
            except Exception:
                continue
        if bp is None:
            return None
        if spec.get("color") and bp.has_attribute("color"):
            bp.set_attribute("color", spec["color"])
        if bp.has_attribute("role_name"):
            bp.set_attribute("role_name", ROLE_PREFIX + cid)
        act = world.try_spawn_actor(bp, tf)
        if act is None:
            tf_hi = carla.Transform(carla.Location(tf.location.x, tf.location.y, tf.location.z + 1.5), tf.rotation)
            act = world.try_spawn_actor(bp, tf_hi)
        if act is not None:
            try:
                act.set_simulate_physics(False)
            except Exception:
                pass
            print(f"[carla_fleet_sync] Spawned 3D proxy {cid} ({bp.id}, color={spec['color']})", flush=True)
        return act

    try:
        while not stop_evt.is_set():
            try:
                with latest_lock:
                    cars = list(latest_cars)
                seen = set()
                for c in cars:
                    cid = str(c.get("id") or "")
                    if not cid or not c.get("online"):
                        continue
                    seen.add(cid)
                    tx = float(c.get("map_x", 0.0))
                    ty = float(c.get("map_y", 0.0))
                    tyaw = float(c.get("yaw", 0.0))
                    ds = disp_state.get(cid)
                    if ds is None or math.hypot(tx - ds[0], ty - ds[1]) > 10.0:
                        ds = [tx, ty, tyaw]
                        disp_state[cid] = ds
                    else:
                        ds[0] += (tx - ds[0]) * 0.45
                        ds[1] += (ty - ds[1]) * 0.45
                        dyaw = math.atan2(math.sin(tyaw - ds[2]), math.cos(tyaw - ds[2]))
                        ds[2] += dyaw * 0.45
                    mx, my, yaw = ds[0], ds[1], ds[2]
                    bz, bpitch = bridge_z_and_pitch(mx, my, yaw)
                    z_off = ENTITY_SPECS.get(cid, {}).get("z_off", 0.06)
                    tf = carla.Transform(
                        carla.Location(x=mx, y=-my, z=bz + z_off),
                        carla.Rotation(pitch=bpitch, yaw=-math.degrees(yaw), roll=0.0),
                    )
                    act = actors.get(cid)
                    if act is None or not act.is_alive:
                        act = _spawn_proxy(cid, tf)
                        if act is not None:
                            actors[cid] = act
                    else:
                        act.set_transform(tf)

                # Hide offline actors cleanly by destroying them
                for cid in list(actors.keys()):
                    if cid not in seen:
                        try:
                            actors[cid].destroy()
                        except Exception:
                            pass
                        del actors[cid]
                        disp_state.pop(cid, None)

                # 计算三台设备 3D 包围盒的 2D 投影凸包，从地面色块层中精准镂空，确保车辆与鸭子永远在地面之上不被遮挡
                if HAS_CV2 and CAM_PROJ_PARAMS is not None:
                    hulls = []
                    for cid, act in list(actors.items()):
                        try:
                            if not act.is_alive:
                                continue
                            bb = act.bounding_box
                            # 略微放大包围盒留出边缘余量，避免边缘泛色
                            bb_pad = carla.BoundingBox(
                                bb.location,
                                carla.Vector3D(bb.extent.x + 0.05, bb.extent.y + 0.05, bb.extent.z + 0.05),
                            )
                            verts = bb_pad.get_world_vertices(act.get_transform())
                            pts2 = project_carla_pts([(v.x, v.y, v.z) for v in verts], CAM_PROJ_PARAMS)
                            if pts2 is not None and len(pts2) >= 3:
                                hulls.append(cv2.convexHull(pts2))
                        except Exception:
                            pass
                    with ACTOR_CUTOUTS_LOCK:
                        ACTOR_CUTOUT_POLYS[:] = hulls
            except Exception:
                pass
            # 严格对齐 CARLA 每一帧 tick 更新 3D 代理位姿，消除异步频率拍频导致的“走一步停一步”
            try:
                world.wait_for_tick(0.2)
            except Exception:
                stop_evt.wait(0.03)
    finally:
        print("[carla_fleet_sync] Cleaning up 3D proxy actors and overview camera...", flush=True)
        httpd.shutdown()
        try:
            cam_actor.stop()
            cam_actor.destroy()
        except Exception:
            pass
        for act in actors.values():
            try:
                act.destroy()
            except Exception:
                pass


if __name__ == "__main__":
    main()
