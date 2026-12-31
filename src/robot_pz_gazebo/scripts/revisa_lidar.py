#!/usr/bin/env python3
"""Espera a que el LiDAR simulado vea algo y termina con código 0; el launch arranca entonces SLAM y Nav2.

Si el primer barrido llega vacío (la casa aún se está cargando), slam_toolbox publica un mapa de 0x0 y no toma otro
barrido hasta que el robot se mueva. Nav2 rechaza ese mapa y el robot nunca se mueve: todo queda trabado."""
import math
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


class RevisaLidar(Node):
    def __init__(self):
        super().__init__('revisa_lidar')
        self.mundo = self.declare_parameter('mundo', '').value
        self.render = self.declare_parameter('render', 'auto').value
        self.inicio, self.barridos, self.ciegos, self.buenos = time.monotonic(), 0, 0, 0
        self.create_subscription(LaserScan, 'scan', self.scan, qos_profile_sensor_data)
        self.create_timer(1.0, self.revisa)

    def scan(self, m):
        self.barridos += 1
        n = sum(math.isfinite(r) for r in m.ranges)
        if n:
            self.buenos += 1
            if self.buenos >= 5:      # varios seguidos: la escena ya está completa
                self.get_logger().info(f'LiDAR bien: {n} de {len(m.ranges)} rayos con rebote '
                                       f'({self.ciegos} barridos vacíos al inicio). Arrancan SLAM y Nav2.')
                raise SystemExit(0)
            return
        self.buenos = 0
        self.ciegos += 1
        if self.ciegos == 100:
            if self.mundo == 'vacio':
                self.get_logger().error('El mundo "vacio" no tiene obstáculos, así que SLAM y Nav2 no arrancan. '
                                        'Usa nav:=false, u otro mundo: mundo:=casa, departamento, casa_familiar o loft.')
            else:
                self.get_logger().error(f'El LiDAR no ve NADA en "{self.mundo}" (todos los rayos en inf), así que SLAM y Nav2 no arrancan. '
                                        f'Es un problema de render de la GPU. Ahora: render:={self.render}. Prueba render:=software, '
                                        'render:=ogre o, con laptop NVIDIA híbrida, render:=nvidia.')

    def revisa(self):
        if not self.barridos and time.monotonic() - self.inicio > 45:
            self.get_logger().error('No llega nada por /scan. Revisa los errores de Gazebo más arriba; si hablan de Ogre, EGL o GLX, prueba render:=software.')
            self.inicio = float('inf')


def main():
    rclpy.init()
    try:
        rclpy.spin(RevisaLidar())
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        sys.exit(1)      # se cerró antes de ver algo: no hay que arrancar la navegación


if __name__ == '__main__':
    main()
