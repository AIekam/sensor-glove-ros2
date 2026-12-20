"""Scena do symulatora: kostka na stole, którą chwytak może złapać, przenieść i odłożyć na pole.

Kinematyka prosta (FK) odpowiada ramie.urdf (v2.3 — pomarańczowe klocki, chwytak obrócony o 90°) — przy zmianie modelu zmień też tutaj.
Bez kolizji i fizyki: chwyt = palce zamknięte do szerokości kostki, gdy kostka jest między nimi;
puszczenie = kostka spada pionowo na stół.
"""
import math

BOK = 0.04                      # m, bok kostki
ROZSTAW = 0.07                  # m, prześwit między otwartymi palcami
GRIP_KOSTKA = (ROZSTAW - BOK) / 2   # 0.015 m — położenie palców, gdy dotykają kostki
TOL_CHWYT = 0.022               # m, jak daleko środek chwytaka może być od środka kostki
G = 9.81
R_ZASIEG = 0.326                # m, promień, na którym chwytak sięga stołu

START = (R_ZASIEG * math.cos(0.6), R_ZASIEG * math.sin(0.6))     # kostka: dłoń ~23° w prawo
POLE = (R_ZASIEG * math.cos(-0.6), R_ZASIEG * math.sin(-0.6))    # pole docelowe: ~23° w lewo
TOL_POLE = 0.03


# ── macierze 4×4 (bez numpy, żeby działało w każdym środowisku) ──────────────
def _mm(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(4)) for j in range(4)] for i in range(4)]


def _tr(x, y, z):
    return [[1, 0, 0, x], [0, 1, 0, y], [0, 0, 1, z], [0, 0, 0, 1]]


def _rz(a):
    c, s = math.cos(a), math.sin(a)
    return [[c, -s, 0, 0], [s, c, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]]


def _ry(a):
    c, s = math.cos(a), math.sin(a)
    return [[c, 0, s, 0], [0, 1, 0, 0], [-s, 0, c, 0], [0, 0, 0, 1]]


def _inv(t):   # odwrotność transformacji sztywnej
    r = [[t[j][i] for j in range(3)] for i in range(3)]
    p = [-sum(r[i][k] * t[k][3] for k in range(3)) for i in range(3)]
    return [r[0] + [p[0]], r[1] + [p[1]], r[2] + [p[2]], [0, 0, 0, 1]]


def fk_chwytak(q_base, q_shoulder):
    """Poza środka chwytu (między palcami, 4.5 cm od płytki) w układzie base_link."""
    t = _mm(_tr(0, 0, 0.04), _rz(q_base))
    t = _mm(t, _tr(0, 0, 0.08))
    t = _mm(t, _ry(0.785 + q_shoulder))
    t = _mm(t, _tr(0, 0, 0.20))
    t = _mm(t, _ry(1.309))
    t = _mm(t, _tr(0, 0, 0.18))
    t = _mm(t, _rz(math.pi / 2))      # chwytak obrócony o 90° (gripper_mount)
    return _mm(t, _tr(0, 0, 0.045))


def kwaternion(t):
    """Macierz obrotu (z 4×4) → (x, y, z, w)."""
    m = t
    tr = m[0][0] + m[1][1] + m[2][2]
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        return ((m[2][1] - m[1][2]) / s, (m[0][2] - m[2][0]) / s, (m[1][0] - m[0][1]) / s, 0.25 * s)
    if m[0][0] > m[1][1] and m[0][0] > m[2][2]:
        s = math.sqrt(1.0 + m[0][0] - m[1][1] - m[2][2]) * 2
        return (0.25 * s, (m[0][1] + m[1][0]) / s, (m[0][2] + m[2][0]) / s, (m[2][1] - m[1][2]) / s)
    if m[1][1] > m[2][2]:
        s = math.sqrt(1.0 + m[1][1] - m[0][0] - m[2][2]) * 2
        return ((m[0][1] + m[1][0]) / s, 0.25 * s, (m[1][2] + m[2][1]) / s, (m[0][2] - m[2][0]) / s)
    s = math.sqrt(1.0 + m[2][2] - m[0][0] - m[1][1]) * 2
    return ((m[0][2] + m[2][0]) / s, (m[1][2] + m[2][1]) / s, 0.25 * s, (m[1][0] - m[0][1]) / s)


class Kostka:
    def __init__(self):
        self.reset()

    def reset(self):
        self.t = _mm(_tr(START[0], START[1], BOK / 2), _rz(0.6))   # poza kostki
        self.trzymana = False
        self.rel = None          # poza kostki względem chwytaka (gdy trzymana)
        self.vz = 0.0            # prędkość spadania

    @property
    def pozycja(self):
        return (self.t[0][3], self.t[1][3], self.t[2][3])

    def na_polu(self):
        x, y, z = self.pozycja
        return (not self.trzymana and z <= BOK / 2 + 1e-4
                and math.hypot(x - POLE[0], y - POLE[1]) < TOL_POLE)

    def stan(self):
        if self.trzymana:
            return 'w chwytaku'
        if self.na_polu():
            return 'na polu ✓'
        return 'spada' if self.pozycja[2] > BOK / 2 + 1e-4 else 'na stole'

    def krok(self, q_base, q_shoulder, grip, dt):
        """Aktualizuje kostkę; zwraca położenie palców do wyświetlenia (palce nie wchodzą w kostkę)."""
        t_ch = fk_chwytak(q_base, q_shoulder)
        if self.trzymana:
            if grip < GRIP_KOSTKA - 0.003:              # palce się rozchyliły → puść
                self.trzymana = False
                x, y, z = self.pozycja
                yaw = math.atan2(self.t[1][0], self.t[0][0])
                self.t = _mm(_tr(x, y, z), _rz(yaw))      # spada prosto, zachowuje obrót wokół pionu
                self.vz = 0.0
            else:
                self.t = _mm(t_ch, self.rel)
                return min(grip, GRIP_KOSTKA)
        else:
            x, y, z = self.pozycja
            if z > BOK / 2:                               # spadanie na stół
                self.vz += G * dt
                self.t[2][3] = max(BOK / 2, z - self.vz * dt)
            d = math.dist((t_ch[0][3], t_ch[1][3], t_ch[2][3]), self.pozycja)
            if d < TOL_CHWYT:
                if grip >= GRIP_KOSTKA:                   # palce doszły do ścianek → chwyt
                    self.trzymana = True
                    self.rel = _mm(_inv(t_ch), self.t)
                    return GRIP_KOSTKA
        return grip
