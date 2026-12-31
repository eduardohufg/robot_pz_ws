#!/usr/bin/env python3
"""Exploración por fronteras: manda a Nav2 al borde entre lo libre y lo desconocido hasta cubrir
el mapa, regresa al punto de partida y guarda el mapa."""
import math
import subprocess

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener


class Explorador(Node):
    def __init__(self):
        super().__init__('explorador')
        self.minimo = self.declare_parameter('frontera_minima', 0.25).value   # m; ignora fronteras más chicas
        self.limite = self.declare_parameter('tiempo_por_meta', 60.0).value
        self.guardar = self.declare_parameter('guardar', '').value
        self.mapa = self.costo = self.inicio = self.meta = self.envio = self.t0 = None
        self.vetadas, self.vacias, self.fase = [], 0, 'explorar'
        self.tf = Buffer()
        self.oyente = TransformListener(self.tf, self)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, 'map', lambda m: setattr(self, 'mapa', m), qos)
        self.create_subscription(OccupancyGrid, 'global_costmap/costmap', lambda m: setattr(self, 'costo', m), qos)
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.create_timer(1.0, self.paso)

    def pose(self):
        try:
            t = self.tf.lookup_transform('map', 'base_footprint', Time()).transform
        except TransformException:
            return None
        return t.translation.x, t.translation.y, 2 * math.atan2(t.rotation.z, t.rotation.w)

    def alcanzable(self, p):
        """Celdas del costmap a las que el robot puede llegar sin chocar, desde su posición actual."""
        i = self.costo.info
        c = np.array(self.costo.data, np.int16).reshape(i.height, i.width)
        libre = (c >= 0) & (c < 99)          # 99 = círculo del robot toca obstáculo
        fila = int((p[1] - i.origin.position.y) / i.resolution)
        col = int((p[0] - i.origin.position.x) / i.resolution)
        visto = np.zeros_like(libre)
        visto[max(fila - 2, 0):fila + 3, max(col - 2, 0):col + 3] = True
        while True:
            n = visto.copy()
            n[1:] |= visto[:-1]
            n[:-1] |= visto[1:]
            n[:, 1:] |= visto[:, :-1]
            n[:, :-1] |= visto[:, 1:]
            n &= libre | visto
            if np.array_equal(n, visto):
                return visto
            visto = n

    def fronteras(self, p):
        """Grupos de celdas libres junto a lo desconocido, ya sin las que no caben o están vetadas."""
        m = self.mapa
        g = np.array(m.data, np.int8).reshape(m.info.height, m.info.width)
        r = m.info.resolution
        libre, nada = (g >= 0) & (g < 50), g < 0
        vecino = np.zeros_like(nada)
        vecino[1:] |= nada[:-1]
        vecino[:-1] |= nada[1:]
        vecino[:, 1:] |= nada[:, :-1]
        vecino[:, :-1] |= nada[:, 1:]
        pend = {tuple(c) for c in np.argwhere(libre & vecino)}
        llega, ic = self.alcanzable(p), self.costo.info
        # la meta necesita espacio para girar: costo < 65 equivale a unos 10 cm libres alrededor del robot
        holgura = np.array(self.costo.data, np.int16).reshape(ic.height, ic.width) < 65
        grupos = []
        while pend:
            pila, grupo = [pend.pop()], []
            while pila:
                c = pila.pop()
                grupo.append(c)
                for dy in (-1, 0, 1):
                    for dx in (-1, 0, 1):
                        v = (c[0] + dy, c[1] + dx)
                        if v in pend:
                            pend.remove(v)
                            pila.append(v)
            if len(grupo) * r < self.minimo:
                continue
            q = np.array(grupo)
            fila = ((m.info.origin.position.y + (q[:, 0] + .5) * r - ic.origin.position.y) / ic.resolution).astype(int)
            col = ((m.info.origin.position.x + (q[:, 1] + .5) * r - ic.origin.position.x) / ic.resolution).astype(int)
            ok = (fila >= 0) & (fila < ic.height) & (col >= 0) & (col < ic.width)
            ok[ok] = llega[fila[ok], col[ok]] & holgura[fila[ok], col[ok]]
            q = q[ok]
            if not len(q):
                continue
            centro = q[np.argmin(np.hypot(*(q - q.mean(0)).T))]
            x = m.info.origin.position.x + (centro[1] + .5) * r
            y = m.info.origin.position.y + (centro[0] + .5) * r
            if all(math.hypot(x - a, y - b) > 0.35 for a, b in self.vetadas):
                grupos.append((x, y, len(grupo) * r))
        return grupos

    def paso(self):
        p = self.pose()
        if self.mapa is None or self.costo is None or p is None or not self.nav.server_is_ready():
            return
        if self.inicio is None:
            self.inicio = p
            self.get_logger().info('Empieza la exploración')
        if self.meta is not None:
            if self.envio and self.get_clock().now() - self.t0 > Duration(seconds=self.limite):
                self.get_logger().warn('Meta tardada; la descarto')
                self.t0 = self.get_clock().now()
                self.envio.cancel_goal_async()
            return
        if self.fase == 'explorar':
            f = self.fronteras(p)
            if f:
                self.vacias = 0
                x, y, _ = min(f, key=lambda k: math.hypot(k[0] - p[0], k[1] - p[1]) - 0.5 * min(k[2], 2.0))
                self.manda(x, y, math.atan2(y - p[1], x - p[0]))
                return
            self.vacias += 1
            if self.vacias < 5:      # espera a que el SLAM actualice el mapa
                return
            self.get_logger().info('Ya no hay fronteras alcanzables; regreso al inicio')
            self.fase = 'regresar'
            self.manda(*self.inicio)
        elif self.fase == 'guardar':
            self.fase = 'fin'
            if self.guardar:
                r = subprocess.run(['ros2', 'run', 'nav2_map_server', 'map_saver_cli', '-f', self.guardar,
                                    '--ros-args', '-p', 'save_map_timeout:=10.0'], capture_output=True, text=True)
                ok = r.returncode == 0
                self.get_logger().info(f'Mapa guardado en {self.guardar}.yaml' if ok else f'No pude guardar el mapa: {r.stderr[-300:]}')
            self.get_logger().info('Exploración terminada')

    def manda(self, x, y, yaw):
        g = NavigateToPose.Goal()
        g.pose.header.frame_id = 'map'
        g.pose.pose.position.x, g.pose.pose.position.y = float(x), float(y)
        g.pose.pose.orientation.z, g.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        self.meta, self.t0 = (x, y), self.get_clock().now()
        self.get_logger().info(f'Meta: ({x:.2f}, {y:.2f})')
        self.nav.send_goal_async(g).add_done_callback(self.aceptada)

    def aceptada(self, fut):
        self.envio = fut.result()
        if not self.envio.accepted:
            self.termina(False)
            return
        self.envio.get_result_async().add_done_callback(
            lambda f: self.termina(f.result().status == GoalStatus.STATUS_SUCCEEDED))

    def termina(self, ok):
        if self.fase == 'regresar':
            self.get_logger().info('De vuelta en el inicio' if ok else 'No pude volver al inicio')
            self.fase = 'guardar'
        else:
            # Llegue o no, esa zona ya se visitó: no se repite
            self.vetadas.append(self.meta)
            if not ok:
                self.get_logger().warn('No llegué a la meta')
        self.meta = self.envio = None


def main():
    rclpy.init()
    try:
        rclpy.spin(Explorador())
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
