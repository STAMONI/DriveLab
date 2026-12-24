#!/usr/bin/env python3
"""DriveLab-roscar 展览大屏展示与控制前端（ROS 2 Node + HTTP 服务）。

启动：
    export ROS_DOMAIN_ID=42 ROS_LOCALHOST_ONLY=0
    source setup_env.sh
    /usr/bin/python3 demo_teach/web_dashboard.py --port 8080

浏览器访问：http://127.0.0.1:8080（或本机局域网 IP:8080）
"""
import argparse
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
import os
from pathlib import Path
import threading
import time

import cv2
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import Log as RosLog
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import BatteryState
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener
import yaml

try:
    from fishbot_msgs.msg import PeerPoseArray
except ImportError:
    PeerPoseArray = None


STATE_LABELS = {
    'idle': '待命准备',
    'drive': '巡航行驶中',
    'align_start': '起步对准中',
    'recover_turn': '原地转向调整',
    'wait_event': '站点停靠中',
    'sync_wait': '双车同步等待',
    'light': '红绿灯识别中',
    'announcing': '语音播报中',
    'final_align': '入库终点对准',
    'cycle_wait': '正在无线充电',
    'paused': '任务已暂停',
    'done': '任务已结束',
}


def yaw_from_q(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class DashboardNode(Node):
    def __init__(self, map_yaml_path, routes_dir):
        super().__init__('web_dashboard')
        self._lock = threading.Lock()

        # 地图加载
        self.map_meta = self._load_map(map_yaml_path)
        self.routes_preview = self._load_routes_preview(routes_dir)

        # 状态数据
        self.pose = None          # {'x':..,'y':..,'yaw':..,'ts':..}
        self.trail = deque(maxlen=400)
        self.peers = {}           # robot_id -> {'x':..,'y':..,'yaw':..,'ts':..}
        self.vel = {'v': 0.0, 'w': 0.0, 'ts': 0.0}
        self.battery = {'pct': None, 'voltage': None, 'current': None, 'status': '未知', 'ts': 0.0}
        self.task = {'state': 'idle', 'label': '未连接任务', 'cycle': 0, 'route': '', 'route_idx': 0, 'route_total': 0, 'reverse': False, 'shuttle_requested': False, 'ts': 0.0}
        self.logs = deque(maxlen=150)

        # 遥控保活（按住方向按钮时由前端心跳续期，超时自动停）
        self._manual_cmd = None   # (v, w, expire_mono)

        # ROS 接口
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.task_pub = self.create_publisher(String, '/demo_teach/command', 10)

        self.create_subscription(Odometry, '/odom', self._on_odom, 20)
        self.create_subscription(BatteryState, '/battery', self._on_battery, 10)
        self.create_subscription(String, '/demo_teach/status', self._on_status, 10)
        self.create_subscription(RosLog, '/rosout', self._on_rosout, 50)
        if PeerPoseArray is not None:
            peer_qos = QoSProfile(
                depth=1,
                history=HistoryPolicy.KEEP_LAST,
                reliability=ReliabilityPolicy.BEST_EFFORT,
                durability=DurabilityPolicy.VOLATILE,
            )
            self.create_subscription(PeerPoseArray, '/peers/poses', self._on_peers, peer_qos)

        self.create_timer(0.1, self._on_timer)
        self.get_logger().info(f'web_dashboard 节点就绪，地图：{map_yaml_path}')

    def _load_map(self, yaml_path):
        yp = Path(yaml_path)
        meta = yaml.safe_load(yp.read_text(encoding='utf-8'))
        img_path = yp.parent / meta['image']
        img = cv2.imread(str(img_path), cv2.IMREAD_GRAYSCALE)
        if img is None:
            raise RuntimeError(f'无法读取地图图片：{img_path}')
        ok, buf = cv2.imencode('.png', img)
        if not ok:
            raise RuntimeError('地图编码 PNG 失败')
        h, w = img.shape
        return {
            'png': buf.tobytes(),
            'width': int(w),
            'height': int(h),
            'resolution': float(meta['resolution']),
            'origin_x': float(meta['origin'][0]),
            'origin_y': float(meta['origin'][1]),
        }

    def _load_routes_preview(self, routes_dir):
        out = {}
        rdir = Path(routes_dir)
        if not rdir.exists():
            return out
        for p in sorted(rdir.glob('route_*.json')):
            try:
                doc = json.loads(p.read_text(encoding='utf-8'))
                pts = doc.get('points') or []
                out[p.name] = [[round(float(pt['x']), 3), round(float(pt['y']), 3)] for pt in pts[::2]]
            except Exception:
                continue
        return out

    def _on_odom(self, msg):
        t = msg.twist.twist
        with self._lock:
            self.vel = {'v': round(float(t.linear.x), 3),
                        'w': round(float(t.angular.z), 3),
                        'ts': time.time()}

    def _on_battery(self, msg):
        pct = float(msg.percentage)
        if 0.0 < pct <= 1.0:
            pct *= 100.0
        st_map = {0: '未知', 1: '充电中', 2: '放电中', 3: '未充电', 4: '已充满'}
        with self._lock:
            self.battery = {
                'pct': round(pct, 1),
                'voltage': round(float(msg.voltage), 2),
                'current': round(float(msg.current), 2),
                'status': st_map.get(int(msg.power_supply_status), '正常'),
                'ts': time.time(),
            }

    def _on_status(self, msg):
        try:
            d = json.loads(msg.data)
        except Exception:
            return
        st = d.get('state', 'idle')
        label = STATE_LABELS.get(st, st)
        if st == 'drive' and d.get('reverse'):
            label = '倒车入库中'
        with self._lock:
            self.task = {
                'state': st,
                'label': label,
                'cycle': int(d.get('cycle', 0)),
                'route': d.get('route', ''),
                'route_idx': int(d.get('route_idx', 0)),
                'route_total': int(d.get('route_total', 0)),
                'reverse': bool(d.get('reverse', False)),
                'shuttle_requested': bool(d.get('shuttle_requested', False)),
                'ts': time.time(),
            }

    def _on_peers(self, msg):
        items = getattr(msg, 'peers', None)
        if items is None:
            items = getattr(msg, 'poses', ())
        now = time.time()
        with self._lock:
            for pp in items:
                rid = getattr(pp, 'robot_id', '')
                if not rid:
                    continue
                p = pp.pose.pose
                if hasattr(p, 'pose'):
                    p = p.pose
                self.peers[rid] = {
                    'x': round(float(p.position.x), 3),
                    'y': round(float(p.position.y), 3),
                    'yaw': round(yaw_from_q(p.orientation), 3),
                    'ts': now,
                }

    def _on_rosout(self, msg):
        name = str(msg.name or '')
        if not any(k in name for k in ('teach_player', 'doubao', 'fishbot', 'amcl', 'web_dashboard')):
            return
        lvl_map = {10: 'DEBUG', 20: 'INFO', 30: 'WARN', 40: 'ERROR', 50: 'FATAL'}
        lvl = lvl_map.get(int(msg.level), 'INFO')
        if lvl == 'DEBUG':
            return
        ts = time.strftime('%H:%M:%S', time.localtime())
        with self._lock:
            self.logs.append({
                'ts': ts,
                'level': lvl,
                'node': name,
                'msg': str(msg.msg),
            })

    def _on_timer(self):
        # 读取 TF map -> base_link
        try:
            tf = self._tf_buffer.lookup_transform('map', 'base_link', rclpy.time.Time())
            x = round(float(tf.transform.translation.x), 3)
            y = round(float(tf.transform.translation.y), 3)
            yaw = round(yaw_from_q(tf.transform.rotation), 3)
            with self._lock:
                self.pose = {'x': x, 'y': y, 'yaw': yaw, 'ts': time.time()}
                if not self.trail or math.hypot(self.trail[-1][0] - x, self.trail[-1][1] - y) >= 0.08:
                    self.trail.append([x, y])
        except Exception:
            pass

        # 手动遥控保活发布
        with self._lock:
            mc = self._manual_cmd
        if mc is not None:
            v, w, exp = mc
            if time.monotonic() <= exp:
                tw = Twist()
                tw.linear.x = float(v)
                tw.angular.z = float(w)
                self.cmd_pub.publish(tw)
            else:
                with self._lock:
                    self._manual_cmd = None
                self.cmd_pub.publish(Twist())

    def set_manual_vel(self, v, w, duration=0.35):
        if v == 0.0 and w == 0.0:
            with self._lock:
                self._manual_cmd = None
            self.cmd_pub.publish(Twist())
            return
        with self._lock:
            self._manual_cmd = (float(v), float(w), time.monotonic() + duration)
        tw = Twist()
        tw.linear.x = float(v)
        tw.angular.z = float(w)
        self.cmd_pub.publish(tw)

    def send_task_cmd(self, cmd):
        now = time.time()
        with self._lock:
            task = dict(self.task)
        subs = self.task_pub.get_subscription_count()
        online = subs > 0 or (now - task['ts'] <= 3.0)
        m = String()
        m.data = str(cmd)
        self.task_pub.publish(m)
        if cmd == 'stop':
            self.set_manual_vel(0.0, 0.0)
        self.get_logger().info(f'[前端指令] 发送任务控制: {cmd} (online={online})')
        if not online:
            return {
                'ok': False,
                'cmd': cmd,
                'player_online': False,
                'state': 'offline',
                'message': 'teach_player 未运行，请先启动示教调度器',
            }
        state = task.get('state', '')
        if cmd == 'run_shuttle':
            msg = '已下发：行人接驳打车（路线2），立即执行' if state in ('idle', 'cycle_wait', 'done') else '已预约：行人接驳打车（路线2），本圈完成后执行'
        elif cmd.startswith('run_route:'):
            rname = cmd.split(':', 1)[1].strip()
            msg = f'已下发：执行 {rname}，立即开始' if state in ('idle', 'cycle_wait', 'done') else f'已预约：{rname}，本圈完成后执行'
        else:
            msg = f'已下发指令：{cmd}'
        return {
            'ok': True,
            'cmd': cmd,
            'player_online': True,
            'state': state,
            'message': msg,
        }

    def snapshot(self):
        now = time.time()
        with self._lock:
            task = dict(self.task)
            online = (now - task['ts'] <= 2.5) and task.get('state') != 'offline'
            if now - task['ts'] > 2.5:
                task['label'] = '未连接任务（空闲）'
                task['state'] = 'offline'
            task['player_online'] = online
            bat = dict(self.battery)
            in_dock = (
                self.pose is not None
                and math.hypot(self.pose['x'] - (-1.755), self.pose['y'] - (-2.470)) <= 0.30
            )
            if in_dock:
                bat['status'] = '正在充电'
                if task['state'] in ('offline', 'idle', 'cycle_wait', 'done'):
                    task['label'] = '正在无线充电'
            peers = {k: v for k, v in self.peers.items() if now - v['ts'] <= 5.0}
            return {
                'map': {
                    'width': self.map_meta['width'],
                    'height': self.map_meta['height'],
                    'resolution': self.map_meta['resolution'],
                    'origin_x': self.map_meta['origin_x'],
                    'origin_y': self.map_meta['origin_y'],
                },
                'pose': self.pose,
                'trail': list(self.trail),
                'peers': peers,
                'routes': self.routes_preview,
                'vel': self.vel,
                'battery': bat,
                'task': task,
                'logs': list(self.logs)[-80:],
            }


HTML_PAGE = r"""<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="utf-8" />
<meta name="viewport" content="width=device-width,initial-scale=1" />
<title>DriveLab FishBot V2 展览监控大屏</title>
<style>
  :root {
    --bg: #0b1220; --card: #121c2f; --border: #23324d;
    --text: #e6eefc; --muted: #8ea2c6; --accent: #38bdf8;
    --green: #22c55e; --warn: #f59e0b; --red: #ef4444;
  }
  * { box-sizing: border-box; }
  body {
    margin: 0; font-family: "Microsoft YaHei", "PingFang SC", system-ui, sans-serif;
    background: var(--bg); color: var(--text); height: 100vh; display: flex; flex-direction: column;
  }
  header {
    padding: 12px 20px; border-bottom: 1px solid var(--border);
    display: flex; align-items: center; justify-content: space-between; background: #0f172a;
  }
  header h1 { margin: 0; font-size: 18px; letter-spacing: 0.5px; color: var(--accent); }
  .badge { padding: 4px 10px; border-radius: 999px; font-size: 13px; font-weight: 600; background: #1e293b; }
  main {
    flex: 1; display: grid; grid-template-columns: 1.35fr 1fr; gap: 14px; padding: 14px; min-height: 0;
  }
  .panel {
    background: var(--card); border: 1px solid var(--border); border-radius: 12px;
    padding: 14px; display: flex; flex-direction: column; min-height: 0;
  }
  .panel h2 { margin: 0 0 10px; font-size: 14px; color: var(--muted); font-weight: 600; }
  #mapWrap { flex: 1; display: flex; align-items: center; justify-content: center; overflow: hidden; background: #080e1a; border-radius: 8px; }
  canvas { max-width: 100%; max-height: 100%; image-rendering: pixelated; }
  .right { display: flex; flex-direction: column; gap: 12px; min-height: 0; }
  .stats { display: grid; grid-template-columns: repeat(3, 1fr); gap: 10px; }
  .stat { background: #0e1626; border: 1px solid var(--border); border-radius: 10px; padding: 10px 12px; }
  .stat .k { font-size: 12px; color: var(--muted); }
  .stat .v { font-size: 20px; font-weight: 700; margin-top: 4px; }
  .stat .sub { font-size: 11px; color: var(--muted); margin-top: 2px; }
  .controls { display: grid; grid-template-columns: 1fr 1fr; gap: 12px; }
  .pad { display: grid; grid-template-columns: repeat(3, 1fr); gap: 6px; }
  .btn {
    border: 1px solid var(--border); background: #1a2740; color: var(--text);
    border-radius: 8px; padding: 10px 6px; font-size: 13px; font-weight: 600;
    cursor: pointer; user-select: none; transition: 0.12s;
  }
  .btn:hover { background: #243658; }
  .btn:active { transform: scale(0.96); background: var(--accent); color: #06101d; }
  .btn.stop { background: #3b141a; border-color: #7f1d1d; color: #fecaca; }
  .btn.stop:active { background: var(--red); color: #fff; }
  .btn.warn { background: #3a290b; border-color: #78350f; color: #fde68a; }
  .btn.ok { background: #103520; border-color: #166534; color: #bbf7d0; }
  .taskBtns { display: flex; flex-direction: column; gap: 8px; justify-content: center; }
  #logs {
    flex: 1; overflow-y: auto; background: #080e1a; border: 1px solid var(--border);
    border-radius: 8px; padding: 8px 10px; font-family: ui-monospace, monospace; font-size: 12px; line-height: 1.5;
  }
  .log-WARN { color: var(--warn); }
  .log-ERROR, .log-FATAL { color: var(--red); }
  .log-INFO { color: #cbd5e1; }
  .green-hit { color: var(--green); font-weight: 700; }
</style>
</head>
<body>
<header>
  <h1>DriveLab FishBot V2 · 自动驾驶演示监控大屏</h1>
  <div style="display:flex;align-items:center;gap:10px;">
    <span id="shuttleBadge" class="badge" style="display:none;background:#78350f;color:#fde68a;border:1px solid #f59e0b;">🙋 接驳点有行人打车 · 正在前往接驳</span>
    <span id="connBadge" class="badge">连接中...</span>
  </div>
</header>
<main>
  <section class="panel">
    <h2>实时地图与车辆位置（TF: map → base_link）</h2>
    <div id="mapWrap"><canvas id="mapCanvas"></canvas></div>
  </section>
  <section class="right">
    <div class="stats">
      <div class="stat">
        <div class="k">任务状态</div>
        <div id="taskState" class="v" style="font-size:16px;color:var(--accent)">--</div>
        <div id="taskSub" class="sub">路线: --</div>
      </div>
      <div class="stat">
        <div class="k">实时速度</div>
        <div id="velVal" class="v">0.00 m/s</div>
        <div id="velSub" class="sub">角速度: 0.00 rad/s</div>
      </div>
      <div class="stat">
        <div class="k">电池电量</div>
        <div id="batVal" class="v">--%</div>
        <div id="batSub" class="sub">电压: -- V</div>
      </div>
    </div>

    <div class="panel">
      <h2>车辆控制与任务调度</h2>
      <div class="controls">
        <div class="pad">
          <div></div>
          <button class="btn" data-v="0.15" data-w="0">▲ 前进</button>
          <div></div>
          <button class="btn" data-v="0" data-w="0.7">◀ 左转</button>
          <button class="btn stop" onclick="sendStop()">■ 急停</button>
          <button class="btn" data-v="0" data-w="-0.7">▶ 右转</button>
          <div></div>
          <button class="btn" data-v="-0.10" data-w="0">▼ 后退</button>
          <div></div>
        </div>
        <div class="taskBtns">
          <button class="btn warn" onclick="sendTask('pause')">⏸ 暂停任务</button>
          <button class="btn ok" onclick="sendTask('resume')">▶ 继续任务</button>
          <button class="btn" style="background:#451a03;border-color:#d97706;color:#fde68a" onclick="sendTask('run_shuttle')">🙋 行人接驳打车（路线2）</button>
          <button class="btn" style="background:#172554;border-color:#1d4ed8;color:#bfdbfe" onclick="sendTask('run_route:route_4.json')">🚗 触发路线4（双车协同）</button>
          <button class="btn stop" onclick="sendTask('stop')">⏹ 停止演示任务</button>
        </div>
        <div id="cmdToast" style="font-size:12px;min-height:18px;margin-top:6px;color:#93c5fd"></div>
      </div>
    </div>

    <div class="panel" style="flex:1;min-height:0;">
      <h2>实时节点日志（/rosout）</h2>
      <div id="logs"></div>
    </div>
  </section>
</main>
<script>
const canvas = document.getElementById('mapCanvas');
const ctx = canvas.getContext('2d');
const mapImg = new Image();
let mapReady = false;
mapImg.onload = () => { mapReady = true; canvas.width = mapImg.width * 2; canvas.height = mapImg.height * 2; };
mapImg.src = '/api/map.png';

function worldToPx(x, y, m) {
  const px = (x - m.origin_x) / m.resolution;
  const py = m.height - 1 - (y - m.origin_y) / m.resolution;
  return [px * 2, py * 2];
}

function drawMap(data) {
  if (!mapReady || !data.map) return;
  const m = data.map;
  ctx.clearRect(0, 0, canvas.width, canvas.height);
  ctx.drawImage(mapImg, 0, 0, canvas.width, canvas.height);

  // 画已录制路线参考线
  ctx.lineWidth = 1.5;
  ctx.strokeStyle = 'rgba(56, 189, 248, 0.25)';
  for (const pts of Object.values(data.routes || {})) {
    if (!pts.length) continue;
    ctx.beginPath();
    pts.forEach(([x, y], i) => {
      const [px, py] = worldToPx(x, y, m);
      if (i === 0) ctx.moveTo(px, py); else ctx.lineTo(px, py);
    });
    ctx.stroke();
  }

  // 画本车历史轨迹
  if (data.trail && data.trail.length > 1) {
    ctx.lineWidth = 2.5;
    ctx.strokeStyle = '#38bdf8';
    ctx.beginPath();
    data.trail.forEach(([x, y], i) => {
      const [px, py] = worldToPx(x, y, m);
      if (i === 0) ctx.moveTo(px, py); else ctx.lineTo(px, py);
    });
    ctx.stroke();
  }

  // 画同网对车
  for (const [rid, pp] of Object.entries(data.peers || {})) {
    const [px, py] = worldToPx(pp.x, pp.y, m);
    ctx.fillStyle = '#f59e0b';
    ctx.beginPath(); ctx.arc(px, py, 7, 0, Math.PI * 2); ctx.fill();
    ctx.fillStyle = '#fde68a'; ctx.font = '12px sans-serif';
    ctx.fillText(rid, px + 9, py + 4);
  }

  // 画本车位置与车头方向
  if (data.pose) {
    const [px, py] = worldToPx(data.pose.x, data.pose.y, m);
    ctx.save();
    ctx.translate(px, py);
    ctx.rotate(-data.pose.yaw);
    ctx.fillStyle = '#22c55e';
    ctx.beginPath();
    ctx.moveTo(13, 0); ctx.lineTo(-9, -8); ctx.lineTo(-5, 0); ctx.lineTo(-9, 8);
    ctx.closePath(); ctx.fill();
    ctx.strokeStyle = '#fff'; ctx.lineWidth = 1.5; ctx.stroke();
    ctx.restore();
  }
}

let holdTimer = null;
function startHold(v, w) {
  const send = () => fetch('/api/cmd_vel', { method:'POST', headers:{'Content-Type':'application/json'}, body: JSON.stringify({v, w}) });
  send();
  clearInterval(holdTimer);
  holdTimer = setInterval(send, 150);
}
function stopHold() {
  if (holdTimer) { clearInterval(holdTimer); holdTimer = null; sendStop(); }
}
function sendStop() {
  clearInterval(holdTimer); holdTimer = null;
  fetch('/api/cmd_vel', { method:'POST', headers:{'Content-Type':'application/json'}, body: JSON.stringify({v:0, w:0}) });
}
async function sendTask(cmd) {
  const toast = document.getElementById('cmdToast');
  try {
    const res = await fetch('/api/task', {
      method: 'POST',
      headers: {'Content-Type':'application/json'},
      body: JSON.stringify({cmd})
    });
    const d = await res.json();
    if (toast) {
      toast.style.color = d.ok ? '#4ade80' : '#f87171';
      toast.textContent = d.message || (d.ok ? `已执行: ${cmd}` : `执行失败: ${cmd}`);
    }
  } catch (e) {
    if (toast) {
      toast.style.color = '#f87171';
      toast.textContent = '请求大屏接口失败';
    }
  }
}
document.querySelectorAll('.pad .btn[data-v]').forEach(btn => {
  const v = parseFloat(btn.dataset.v), w = parseFloat(btn.dataset.w);
  btn.addEventListener('mousedown', () => startHold(v, w));
  btn.addEventListener('touchstart', (e) => { e.preventDefault(); startHold(v, w); });
});
window.addEventListener('mouseup', stopHold);
window.addEventListener('touchend', stopHold);

async function poll() {
  try {
    const res = await fetch('/api/state');
    const d = await res.json();
    document.getElementById('connBadge').textContent = d.pose ? `在线 (${d.pose.x}, ${d.pose.y})` : '等待定位 TF';
    document.getElementById('shuttleBadge').style.display = d.task.shuttle_requested ? 'inline-block' : 'none';
    document.getElementById('taskState').textContent = d.task.label || '--';
    document.getElementById('taskSub').textContent = d.task.route ? `${d.task.route} · ${d.task.route_idx}/${d.task.route_total} · 第${d.task.cycle}圈` : '暂无运行路线';
    document.getElementById('velVal').textContent = `${d.vel.v.toFixed(2)} m/s`;
    document.getElementById('velSub').textContent = `角速度: ${d.vel.w.toFixed(2)} rad/s`;
    document.getElementById('batVal').textContent = d.battery.pct !== null ? `${d.battery.pct}%` : '--%';
    document.getElementById('batSub').textContent = d.battery.voltage !== null ? `${d.battery.voltage} V · ${d.battery.status}` : '等待 /battery';

    drawMap(d);

    const logBox = document.getElementById('logs');
    const atBottom = logBox.scrollHeight - logBox.scrollTop - logBox.clientHeight < 30;
    logBox.innerHTML = d.logs.map(l => {
      const cls = l.msg.includes('判断为绿灯') ? 'green-hit' : `log-${l.level}`;
      return `<div class="${cls}">[${l.ts}][${l.level}][${l.node}] ${l.msg.replace(/</g,'&lt;')}</div>`;
    }).join('');
    if (atBottom) logBox.scrollTop = logBox.scrollHeight;
  } catch (e) {
    document.getElementById('connBadge').textContent = '连接断开';
  }
}
setInterval(poll, 200);
poll();
</script>
</body>
</html>
"""


def make_handler(node: DashboardNode):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, format, *args):
            return  # 静音 HTTP 访问日志

        def _send(self, code, ctype, body):
            self.send_response(code)
            self.send_header('Content-Type', ctype)
            self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            if self.path == '/' or self.path.startswith('/index.html'):
                self._send(200, 'text/html; charset=utf-8', HTML_PAGE.encode('utf-8'))
            elif self.path == '/api/map.png':
                self._send(200, 'image/png', node.map_meta['png'])
            elif self.path == '/api/state':
                body = json.dumps(node.snapshot(), ensure_ascii=False).encode('utf-8')
                self._send(200, 'application/json; charset=utf-8', body)
            else:
                self._send(404, 'text/plain', b'Not Found')

        def do_POST(self):
            length = int(self.headers.get('Content-Length', 0))
            raw = self.rfile.read(length) if length > 0 else b'{}'
            try:
                data = json.loads(raw.decode('utf-8'))
            except Exception:
                data = {}
            if self.path == '/api/cmd_vel':
                node.set_manual_vel(float(data.get('v', 0.0)), float(data.get('w', 0.0)))
                self._send(200, 'application/json', b'{"ok":true}')
            elif self.path == '/api/task':
                cmd = str(data.get('cmd', '')).strip().lower()
                if cmd in ('pause', 'resume', 'stop', 'run_shuttle') or cmd.startswith('run_route:'):
                    resp = node.send_task_cmd(cmd)
                else:
                    resp = {'ok': False, 'cmd': cmd, 'player_online': False, 'message': f'未知指令: {cmd}'}
                body = json.dumps(resp, ensure_ascii=False).encode('utf-8')
                self._send(200, 'application/json; charset=utf-8', body)
            else:
                self._send(404, 'text/plain', b'Not Found')

    return Handler


def main():
    ap = argparse.ArgumentParser(description='DriveLab-roscar 展览大屏前端')
    ap.add_argument('--host', default='0.0.0.0')
    ap.add_argument('--port', type=int, default=8080)
    ap.add_argument('--map-yaml', default='src/fishbot_nav2/maps/slam_with_bar.yaml')
    ap.add_argument('--routes-dir', default='demo_teach/routes')
    args, ros_args = ap.parse_known_args()

    rclpy.init(args=['--ros-args'] + ros_args if ros_args else None)
    node = DashboardNode(args.map_yaml, args.routes_dir)
    srv = ThreadingHTTPServer((args.host, args.port), make_handler(node))
    th = threading.Thread(target=srv.serve_forever, daemon=True)
    th.start()
    node.get_logger().info(f'大屏前端已启动：http://127.0.0.1:{args.port}')
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        srv.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
