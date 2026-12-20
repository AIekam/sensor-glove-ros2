"""Symulator rękawicy: suwaki dłoni (phi, theta, z) → mapowanie v2.2 → /joint_states.

Zastępuje joint_state_publisher_gui — steruje się kątami dłoni, a nie stawami ramienia,
więc w RViz widać hamowanie barku przy stole tak jak w docelowym węźle.
Na stole stoi kostka (scena.py): złap ją, przenieś i odłóż na zielone pole (/scena → RViz).
"""
import math
import sys
import tkinter as tk

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from visualization_msgs.msg import Marker, MarkerArray

from mapowanie import mapuj
from scena import BOK, POLE, TOL_POLE, Kostka, kwaternion

OKRES_MS = 20   # 50 Hz
DT = OKRES_MS / 1000.0
TAU = 0.12      # s — stała czasowa wygładzania (tylko podgląd; suwak skacze, dłoń nie)


# Demo: (phi, theta, z, czas dojścia [s]) — pełne przeniesienie kostki na pole
P = 23
DEMO = [
    (P, -10, 0, 1.5),     # nad kostkę
    (P, 60, 0, 1.5),      # opuść do stołu (hamowanie barku)
    (P, 60, 1, 0.8),      # zaciśnij pięść → chwyt
    (P, -25, 1, 1.5),     # podnieś
    (0, -25, 1, 1.2),     # obrót z kostką
    (0, -25, 1, 1.5),     # chwila przerwy
    (-P, -25, 1, 1.2),    # nad pole
    (-P, 60, 1, 1.5),     # opuść
    (-P, 60, 0, 0.8),     # otwórz dłoń → puść
    (-P, -10, 0, 1.2),    # odjedź
    (0, 0, 0, 1.5),       # pozycja zero
]


class Demo:
    def __init__(self):
        self.t = None

    def start(self, phi, theta, z):
        self.punkty = [(phi, theta, z, 0.0)] + DEMO
        self.t = 0.0

    def krok(self, dt):
        """Zwraca (phi, theta, z) albo None, gdy demo nie trwa."""
        if self.t is None:
            return None
        self.t += dt
        t = self.t
        for (a, b) in zip(self.punkty, self.punkty[1:]):
            if t <= b[3]:
                u = t / b[3]
                u = u * u * (3 - 2 * u)            # płynny start i stop
                return tuple(a[i] + u * (b[i] - a[i]) for i in range(3))
            t -= b[3]
        self.t = None
        return self.punkty[-1][:3]


class RekawicaSim(Node):
    def __init__(self):
        super().__init__('rekawica_sim')
        self.pub = self.create_publisher(JointState, 'joint_states', 10)
        self.pub_scena = self.create_publisher(MarkerArray, 'scena', 10)
        self.q = [0.0, 0.0, 0.0]
        self.alfa = 1.0 - math.exp(-DT / TAU)
        self.kostka = Kostka()

    def krok(self, phi, theta, z):
        cel = mapuj(phi, theta, z)
        self.q = [q + self.alfa * (c - q) for q, c in zip(self.q, cel)]
        grip = self.kostka.krok(self.q[0], self.q[1], self.q[2], DT)

        teraz = self.get_clock().now().to_msg()
        msg = JointState()
        msg.header.stamp = teraz
        msg.name = ['base_rotation', 'shoulder', 'gripper']
        msg.position = [self.q[0], self.q[1], grip]
        self.pub.publish(msg)
        self.publikuj_scene(teraz)
        return cel

    def publikuj_scene(self, stamp):
        k = Marker()
        k.header.frame_id, k.header.stamp = 'base_link', stamp
        k.ns, k.id, k.type = 'scena', 0, Marker.CUBE
        x, y, z = self.kostka.pozycja
        k.pose.position.x, k.pose.position.y, k.pose.position.z = x, y, z
        (k.pose.orientation.x, k.pose.orientation.y,
         k.pose.orientation.z, k.pose.orientation.w) = kwaternion(self.kostka.t)
        k.scale.x = k.scale.y = k.scale.z = BOK
        if self.kostka.na_polu():
            k.color.r, k.color.g, k.color.b = 0.2, 0.8, 0.35
        else:
            k.color.r, k.color.g, k.color.b = 0.15, 0.45, 0.95
        k.color.a = 1.0

        p = Marker()
        p.header.frame_id, p.header.stamp = 'base_link', stamp
        p.ns, p.id, p.type = 'scena', 1, Marker.CYLINDER
        p.pose.position.x, p.pose.position.y, p.pose.position.z = POLE[0], POLE[1], 0.001
        p.pose.orientation.w = 1.0
        p.scale.x = p.scale.y = 2 * TOL_POLE + BOK
        p.scale.z = 0.002
        p.color.r, p.color.g, p.color.b, p.color.a = 0.2, 0.75, 0.35, 0.55
        self.pub_scena.publish(MarkerArray(markers=[k, p]))


def main():
    rclpy.init()
    node = RekawicaSim()

    okno = tk.Tk()
    okno.title('Rękawica — symulator (Mapowanie v2.2)')

    def suwak(etykieta, od, do, krok):
        s = tk.Scale(okno, label=etykieta, from_=od, to=do, resolution=krok,
                     orient=tk.HORIZONTAL, length=420)
        s.pack(padx=10, pady=4)
        return s

    s_phi = suwak('phi — roll dłoni [°]  (+ dłoń w prawo)', -90, 90, 1)
    s_theta = suwak('theta — pitch dłoni [°]  (+ palce w dół)', -90, 90, 1)
    s_z = suwak('z — zgięcie palca  (1 = pięść)', 0, 1, 0.01)
    wynik = tk.Label(okno, font=('Menlo', 12), justify=tk.LEFT)
    wynik.pack(padx=10, pady=8)
    przyciski = tk.Frame(okno)
    przyciski.pack(pady=4)
    tk.Button(przyciski, text='Zero', command=lambda: [s.set(0) for s in (s_phi, s_theta, s_z)]).pack(side=tk.LEFT, padx=4)
    tk.Button(przyciski, text='Nowa kostka', command=node.kostka.reset).pack(side=tk.LEFT, padx=4)
    demo = Demo()

    def start_demo():
        node.kostka.reset()
        demo.start(s_phi.get(), s_theta.get(), s_z.get())

    tk.Button(przyciski, text='Demo ▶', command=start_demo).pack(side=tk.LEFT, padx=4)
    tk.Label(okno, text='Zadanie: dłoń w prawo ~23°, palce w dół ~60°, zaciśnij pięść,\n'
                        'podnieś, obróć w lewo ~23°, opuść i otwórz dłoń nad zielonym polem.',
             fg='gray').pack(padx=10, pady=(0, 8))

    def petla():
        if not rclpy.ok():
            okno.destroy()
            return
        d = demo.krok(DT)
        if d is not None:
            s_phi.set(round(d[0])); s_theta.set(round(d[1])); s_z.set(round(d[2], 2))
            qb, qs, g = node.krok(*d)
        else:
            qb, qs, g = node.krok(s_phi.get(), s_theta.get(), s_z.get())
        wynik.config(text=f'podstawa {math.degrees(qb):6.1f}°\n'
                          f'bark     {math.degrees(qs):6.1f}°  ({qs:+.3f} rad)\n'
                          f'chwytak  {g * 1000:6.1f} mm\n'
                          f'kostka   {node.kostka.stan()}')
        rclpy.spin_once(node, timeout_sec=0)
        okno.after(OKRES_MS, petla)

    if '--demo' in sys.argv:              # automatyczny start (np. do nagrania / zrzutu)
        okno.after(4000, start_demo)
    petla()
    try:
        okno.mainloop()
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
