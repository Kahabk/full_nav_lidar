"""WASD teleop in a small window (real key-down/key-up, several keys at once).

  W / S          forward / back
  A / D          spin left / right in place
  W+A, W+D       forward arc (S+A, S+D: backward arc)
  hold Shift     tight arc instead of wide
  Up / Down      speed +/- 10 %
  Space          stop (also: release all keys, or click outside the window)
"""
import os
import subprocess

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node

os.environ.setdefault("PYGAME_HIDE_SUPPORT_PROMPT", "1")
import pygame  # noqa: E402


def wheels_for(keys, speed, spin, wide, tight):
    """Return (left, right) wheel fractions for the keys held."""
    fwd = keys["w"] - keys["s"]
    turn = keys["a"] - keys["d"]            # + = left
    if keys["space"] or (fwd == 0 and turn == 0):
        return 0.0, 0.0
    if fwd == 0:
        return -turn * spin, turn * spin
    inner = (tight if keys["shift"] else wide) * speed
    outer = speed
    if turn > 0:
        left, right = inner, outer
    elif turn < 0:
        left, right = outer, inner
    else:
        left = right = speed
    return fwd * left, fwd * right


class Teleop(Node):
    def __init__(self):
        super().__init__("teleop")
        p = self.declare_parameter
        self.track = p("track_width", 0.31).value
        self.vmax = p("max_wheel_speed", 0.30).value
        self.speed = p("speed", 0.6).value
        self.spin = p("spin_speed", 0.8).value
        self.wide = p("wide_arc_inner", 0.5).value
        self.tight = p("tight_arc_inner", 0.0).value
        self.pub = self.create_publisher(Twist, "cmd_vel", 10)
        self.zeros_left = 0

        pygame.init()
        self.screen = pygame.display.set_mode((420, 230))
        pygame.display.set_caption("Robot teleop - keep this window focused")
        self.font = pygame.font.SysFont(None, 26)
        win = pygame.display.get_wm_info().get("window")
        # keep the window above RViz so it can't be hidden (keys only work while it has focus)
        subprocess.run(["wmctrl", "-i", "-r", hex(win), "-b", "add,above"], check=False,
                       stderr=subprocess.DEVNULL)
        self.get_logger().info(f"window {win} ({pygame.display.get_driver()}), always on top")
        self.create_timer(0.05, self.tick)

    def publish(self, left, right):
        """Wheel fractions -> Twist (exact inverse of the serial bridge's mapping)."""
        msg = Twist()
        msg.linear.x = (left + right) / 2.0 * self.vmax
        msg.angular.z = (right - left) / self.track * self.vmax
        self.pub.publish(msg)

    def tick(self):
        for ev in pygame.event.get():
            if ev.type == pygame.QUIT:
                raise KeyboardInterrupt
            if ev.type == pygame.KEYDOWN and ev.key == pygame.K_UP:
                self.speed = min(1.0, round(self.speed + 0.1, 2))
            if ev.type == pygame.KEYDOWN and ev.key == pygame.K_DOWN:
                self.speed = max(0.1, round(self.speed - 0.1, 2))
        k = pygame.key.get_pressed()
        focused = pygame.key.get_focused()
        keys = {
            "w": focused and k[pygame.K_w], "s": focused and k[pygame.K_s],
            "a": focused and k[pygame.K_a], "d": focused and k[pygame.K_d],
            "space": k[pygame.K_SPACE],
            "shift": k[pygame.K_LSHIFT] or k[pygame.K_RSHIFT],
        }
        keys = {n: int(bool(v)) for n, v in keys.items()}
        left, right = wheels_for(keys, self.speed, self.spin, self.wide, self.tight)

        if left or right:
            self.publish(left, right)
            self.zeros_left = 10            # after release: 0.5 s of explicit stops
        elif self.zeros_left > 0:           # then go quiet so Nav2 can use /cmd_vel
            self.publish(0.0, 0.0)
            self.zeros_left -= 1
        self.draw(left, right, keys, focused)

    def draw(self, left, right, keys, focused):
        self.screen.fill((25, 25, 30))
        moving = left or right
        lines = [
            ("W/S fwd/back  A/D spin  W+A/W+D arc", (200, 200, 200)),
            ("Shift = tight arc   Up/Down = speed   Space = stop", (200, 200, 200)),
            (f"speed {self.speed:.0%}   arc {'TIGHT' if keys['shift'] else 'wide'}", (255, 255, 255)),
            (f"left {left:+.2f}   right {right:+.2f}", (120, 255, 120) if moving else (160, 160, 160)),
            ("READY - keys go to the robot" if focused
             else "NOT FOCUSED - click this window to drive", (120, 255, 120) if focused else (255, 90, 90)),
        ]
        for i, (text, color) in enumerate(lines):
            self.screen.blit(self.font.render(text, True, color), (14, 14 + 40 * i))
        pygame.display.flip()


def main():
    # keep the context alive on Ctrl+C so the final stop below can still be published
    rclpy.init(signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)
    node = Teleop()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.publish(0.0, 0.0)
        pygame.quit()
        node.destroy_node()
        rclpy.try_shutdown()
