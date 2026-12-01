"""Funções de geometria, reutilizáveis por qualquer nó."""
import math


def yaw_to_quaternion(yaw_rad: float):
    """Yaw (rad) -> quatérnio (x, y, z, w)."""
    return 0.0, 0.0, math.sin(yaw_rad / 2.0), math.cos(yaw_rad / 2.0)


def quaternion_to_yaw(q) -> float:
    """Quaternion (msg ROS) -> yaw (rad)."""
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def wrap_angle(angle_rad: float) -> float:
    """Normaliza ângulo para [-pi, pi]."""
    return math.atan2(math.sin(angle_rad), math.cos(angle_rad))
