#!/usr/bin/env python3
"""Run one taught route with bounded runtime and a local execution record."""
import json
import math
from pathlib import Path
import sys
import time

import rclpy
from rclpy.signals import SignalHandlerOptions

from teach_player import TeachPlayer, parse_args


def main():
    args, ros_args = parse_args(sys.argv[1:])
    args.cycles = 1
    rclpy.init(args=ros_args or None, signal_handler_options=SignalHandlerOptions.NO)
    node = None
    trace = []
    started = time.monotonic()
    last_log = 0.
    last_state = None
    completed_pending = False
    reason = ''
    report_dir = Path(__file__).resolve().parent / 'review'
    report_dir.mkdir(exist_ok=True)
    try:
        node = TeachPlayer(args)
        while rclpy.ok() and node._state != 'done':
            rclpy.spin_once(node, timeout_sec=.05)
            elapsed = time.monotonic() - started
            if node._state != last_state:
                print('STATE', round(elapsed, 1), node._state, 'event', node._event_i, flush=True)
                if (node._state == 'announcing' and node._speech_next == 'done'
                        and node._route_points and node._route_idx >= len(node._route_points)):
                    completed_pending = True
                last_state = node._state
            if elapsed - last_log >= 5:
                last_log = elapsed
                row = dict(elapsed=round(elapsed, 2), state=node._state,
                           pose=node._pose, route_idx=node._route_idx,
                           segment_i=node._seg_i, event_i=node._event_i,
                           obstacle_wait=node._stop_logged)
                trace.append(row)
                print('PROGRESS', json.dumps(row), flush=True)
                if node._image is not None:
                    import cv2
                    cv2.imwrite(str(report_dir / 'camera_live.jpg'), node._image)
            if node._state == 'drive' and node._pose is not None and node._seg_targets:
                x, y, _ = node._pose
                lo = max(0, node._seg_i-3)
                hi = min(len(node._seg_targets), node._seg_i+5)
                deviation = min(math.hypot(x-a, y-b) for a, b in node._seg_targets[lo:hi])
                if deviation > .25:
                    reason = f'路线偏差 {deviation:.3f}m 超过0.25m'
                    break
            if elapsed > 600:
                reason = '超过10分钟执行期限'
                break
    except KeyboardInterrupt:
        reason = '人工中止'
    except Exception as exc:
        reason = f'{type(exc).__name__}: {exc}'
    finally:
        completed = bool(node and completed_pending and node._state == 'done' and not reason)
        if node is not None:
            if rclpy.ok():
                for _ in range(5):
                    node._stop()
                    time.sleep(.05)
            result = dict(completed=completed,
                          reason=reason or ('' if completed else '演示提前停车，请检查日志'),
                          elapsed=time.monotonic()-started, trace=trace,
                          final_pose=node._pose, events_consumed=node._event_i,
                          routes_dir=args.routes_dir)
            report = report_dir / ('run_' + time.strftime('%Y%m%d_%H%M%S') + '.json')
            report.write_text(json.dumps(result, ensure_ascii=False, indent=2)+'\n')
            print('RESULT', json.dumps({k: v for k, v in result.items() if k != 'trace'}, ensure_ascii=False), flush=True)
            print('REPORT', report, flush=True)
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0 if completed else 1


if __name__ == '__main__':
    sys.exit(main())
