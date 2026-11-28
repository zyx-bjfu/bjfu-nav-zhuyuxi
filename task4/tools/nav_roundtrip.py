#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Nav2 往返避障演示：第 1 趟回 A，第 2 趟去 B，供外部录屏。

前置条件（必须先做完，本脚本不设任何参数）：
  1. 仿真已启动且 Nav2 各节点 active
  2. inflation_layer.inflation_radius 已设为 0.30（全局 / 局部）
  3. velocity_smoother max_velocity 已设为 [0.8, 0.8, 1.5]
  4. 已注入初始位姿 A

之所以不在脚本里设参数：velocity_smoother 的参数服务实测响应需 75 s，
而 ros2 param set 对未就绪节点会无限等待、不超时，放在脚本里会像卡死。

用法: python3 nav_roundtrip.py
"""
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from nav2_msgs.action import NavigateToPose

# 由全局 costmap 上的 8 邻域 BFS 选出，两点 cost 均为 0
# A->B 直线 5.84 m，规划路径 8.37 m，绕行比 1.43（必须绕过中部竖柱）
A = (0.633, 0.000)
B = (6.433, 0.659)


class Nav(Node):
    def __init__(self):
        super().__init__('nav_roundtrip')
        self.ac = ActionClient(self, NavigateToPose, 'navigate_to_pose')

    def go(self, x, y, timeout=80.0):
        if not self.ac.wait_for_server(timeout_sec=15.0):
            print('  ! navigate_to_pose 服务不可用')
            return False
        g = NavigateToPose.Goal()
        g.pose.header.frame_id = 'map'
        g.pose.pose.position.x = float(x)
        g.pose.pose.position.y = float(y)
        g.pose.pose.orientation.w = 1.0
        t0 = time.time()
        fut = self.ac.send_goal_async(g)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=15.0)
        gh = fut.result()
        if gh is None or not gh.accepted:
            print('  ! 目标被拒绝')
            return False
        rf = gh.get_result_async()
        rclpy.spin_until_future_complete(self, rf, timeout_sec=timeout)
        if not rf.done():
            print('  ! 超时')
            return False
        st = rf.result().status          # 4 = SUCCEEDED
        print('  -> (%.3f, %.3f)  status=%d  用时 %.1f s'
              % (x, y, st, time.time() - t0), flush=True)
        return st == 4


def main():
    rclpy.init()
    nav = Nav()

    print('*** 8 秒后开始跑，现在按下录屏并把 RViz 摆好 ***', flush=True)
    for i in range(8, 0, -1):
        print('  %d ...' % i, flush=True)
        time.sleep(1)

    t0 = time.time()
    print('第 1 趟：回到 A', flush=True)
    nav.go(*A)
    print('第 2 趟：前往 B', flush=True)
    nav.go(*B)
    print('两趟合计 %.1f s' % (time.time() - t0), flush=True)
    print('跑完了，可以停止录制', flush=True)

    nav.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()