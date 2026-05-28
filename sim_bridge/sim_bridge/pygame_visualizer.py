#!/usr/bin/env python3
"""
pygame_visualizer.py — 订阅 /sim_ground_truth，用 Pygame 渲染 ROV 实时轨迹.

运行方式：
  source /opt/ros/jazzy/setup.bash && source ~/ros2_ws/install/setup.bash
  ros2 run sim_bridge pygame_visualizer

事件循环说明：
  主线程同时承担 Pygame 渲染循环和 ROS 回调处理。
  每帧调用 rclpy.spin_once(timeout_sec=0) 非阻塞地消费一次 ROS 消息队列，
  不会阻塞 Pygame 事件，也不需要额外线程。
"""

import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Pose
import pygame
import sys

# ─── 可视化参数 ────────────────────────────────────────────────────────────────
WIDTH, HEIGHT = 900, 700
BG_COLOR      = (18, 18, 28)
TRAIL_COLOR   = (80, 200, 120)
ROV_COLOR     = (60, 160, 255)
ARROW_COLOR   = (255, 220, 60)
GRID_COLOR    = (35, 35, 55)
TEXT_COLOR    = (200, 200, 200)
SCALE         = 50          # 像素/米
ROV_W, ROV_H  = 30, 18     # ROV 矩形像素尺寸（宽=前向，高=侧向）
MAX_TRAIL     = 3000        # 最多保存的轨迹点数


class PygameVisualizerNode(Node):
    """订阅 /sim_ground_truth，缓存位姿和轨迹供 Pygame 渲染."""

    def __init__(self):
        super().__init__('pygame_visualizer')
        self.x   = 0.0
        self.y   = 0.0
        self.yaw = 0.0
        self.trail: list[tuple[float, float]] = []

        self.create_subscription(Pose, '/sim_ground_truth', self._gt_callback, 10)
        self.get_logger().info('pygame_visualizer 已启动，等待 /sim_ground_truth ...')

    def _gt_callback(self, msg: Pose):
        self.x = msg.position.x
        self.y = msg.position.y
        # 从四元数解码 yaw
        self.yaw = 2.0 * math.atan2(msg.orientation.z, msg.orientation.w)
        self.trail.append((self.x, self.y))
        if len(self.trail) > MAX_TRAIL:
            self.trail.pop(0)


# ─── 辅助函数 ──────────────────────────────────────────────────────────────────

def world_to_screen(wx: float, wy: float, cx: float, cy: float) -> tuple[int, int]:
    """世界坐标 → 屏幕坐标（Y 轴翻转，以画布中心为锚点）."""
    sx = WIDTH  // 2 + (wx - cx) * SCALE
    sy = HEIGHT // 2 - (wy - cy) * SCALE   # ROS Y 轴向上，屏幕 Y 向下
    return int(sx), int(sy)


def draw_grid(surface: pygame.Surface, cx: float, cy: float):
    """以世界坐标画网格线（每 1 m 一格）."""
    # 计算当前视口覆盖的世界坐标范围
    half_w = (WIDTH  / 2) / SCALE + 1
    half_h = (HEIGHT / 2) / SCALE + 1
    x_min  = math.floor(cx - half_w)
    x_max  = math.ceil(cx + half_w)
    y_min  = math.floor(cy - half_h)
    y_max  = math.ceil(cy + half_h)

    for gx in range(x_min, x_max + 1):
        sx, _ = world_to_screen(gx, 0, cx, cy)
        pygame.draw.line(surface, GRID_COLOR, (sx, 0), (sx, HEIGHT))
    for gy in range(y_min, y_max + 1):
        _, sy = world_to_screen(0, gy, cx, cy)
        pygame.draw.line(surface, GRID_COLOR, (0, sy), (WIDTH, sy))


def draw_rov(surface: pygame.Surface, sx: int, sy: int, yaw: float):
    """在屏幕坐标 (sx, sy) 处，按 yaw 角绘制 ROV 矩形 + 前向箭头."""
    # 生成矩形的四个角（以原点为中心，X 轴为前向）
    hw, hh = ROV_W / 2, ROV_H / 2
    corners_local = [(-hw, -hh), (hw, -hh), (hw, hh), (-hw, hh)]

    # 旋转并平移到屏幕位置（注意屏幕 Y 轴向下，yaw 顺时针为正）
    angle = -yaw   # Pygame 角度：顺时针为正，与 ROS yaw 方向相反
    cos_a, sin_a = math.cos(angle), math.sin(angle)
    corners = []
    for lx, ly in corners_local:
        rx = lx * cos_a - ly * sin_a + sx
        ry = lx * sin_a + ly * cos_a + sy
        corners.append((rx, ry))

    pygame.draw.polygon(surface, ROV_COLOR, corners)
    pygame.draw.polygon(surface, (100, 200, 255), corners, 2)

    # 前向箭头（从中心到前端）
    arrow_len = ROV_W * 0.7
    ax = sx + arrow_len * cos_a
    ay = sy + arrow_len * sin_a
    pygame.draw.line(surface, ARROW_COLOR, (sx, sy), (int(ax), int(ay)), 3)
    # 箭头尖
    tip_len = 8
    left_angle  = angle + math.radians(150)
    right_angle = angle - math.radians(150)
    pygame.draw.line(surface, ARROW_COLOR,
                     (int(ax), int(ay)),
                     (int(ax + tip_len * math.cos(left_angle)),
                      int(ay + tip_len * math.sin(left_angle))), 2)
    pygame.draw.line(surface, ARROW_COLOR,
                     (int(ax), int(ay)),
                     (int(ax + tip_len * math.cos(right_angle)),
                      int(ay + tip_len * math.sin(right_angle))), 2)


def draw_trail(surface: pygame.Surface, trail: list, cx: float, cy: float):
    """绘制历史轨迹线."""
    if len(trail) < 2:
        return
    points = [world_to_screen(wx, wy, cx, cy) for wx, wy in trail]
    pygame.draw.lines(surface, TRAIL_COLOR, False, points, 2)


def draw_hud(surface: pygame.Surface, font: pygame.font.Font,
             node: PygameVisualizerNode):
    """左上角显示当前位姿数据."""
    lines = [
        f'X:   {node.x:+.3f} m',
        f'Y:   {node.y:+.3f} m',
        f'Yaw: {math.degrees(node.yaw):+.2f}°',
        f'Trail: {len(node.trail)} pts',
    ]
    for i, text in enumerate(lines):
        surf = font.render(text, True, TEXT_COLOR)
        surface.blit(surf, (10, 10 + i * 22))


# ─── 主循环 ────────────────────────────────────────────────────────────────────

def main(args=None):
    rclpy.init(args=args)
    node = PygameVisualizerNode()

    pygame.init()
    screen = pygame.display.set_mode((WIDTH, HEIGHT))
    pygame.display.set_caption('ROV Ground Truth Visualizer — /sim_ground_truth')
    clock  = pygame.time.Clock()
    font   = pygame.font.SysFont('monospace', 16)

    running = True
    while running:
        # ── 1. Pygame 事件 ──
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                running = False
            elif event.type == pygame.KEYDOWN and event.key == pygame.K_c:
                node.trail.clear()   # 按 C 清除轨迹

        # ── 2. 非阻塞消费 ROS 消息队列 ──
        rclpy.spin_once(node, timeout_sec=0)

        # ── 3. 渲染 ──
        screen.fill(BG_COLOR)

        # 以当前 ROV 位置为视口中心
        cx, cy = node.x, node.y

        draw_grid(screen, cx, cy)
        draw_trail(screen, node.trail, cx, cy)

        sx, sy = world_to_screen(node.x, node.y, cx, cy)
        draw_rov(screen, sx, sy, node.yaw)
        draw_hud(screen, font, node)

        # 屏幕正中心十字准星
        pygame.draw.line(screen, (80, 80, 100), (WIDTH//2 - 10, HEIGHT//2),
                         (WIDTH//2 + 10, HEIGHT//2), 1)
        pygame.draw.line(screen, (80, 80, 100), (WIDTH//2, HEIGHT//2 - 10),
                         (WIDTH//2, HEIGHT//2 + 10), 1)

        hint = font.render('[C] 清除轨迹   [Q/关闭窗口] 退出', True, (80, 80, 100))
        screen.blit(hint, (10, HEIGHT - 26))

        pygame.display.flip()
        clock.tick(60)

        # ── 4. 响应 Q 键退出 ──
        keys = pygame.key.get_pressed()
        if keys[pygame.K_q]:
            running = False

    pygame.quit()
    node.destroy_node()
    rclpy.shutdown()
    sys.exit(0)


if __name__ == '__main__':
    main()
