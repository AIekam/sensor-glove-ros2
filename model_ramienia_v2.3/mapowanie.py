"""Mapowanie dłoń → ramię (Notion: Mapowanie v2.2, zgoda A i M 19.11.2026).

phi   – roll dłoni [°],  > 0 dłoń w prawo
theta – pitch dłoni [°], > 0 palce w dół
z     – zgięcie palca 0..1, 1 = pięść
"""
import math

BASE_LIM = 1.57          # rad
SHOULDER_UP_LIM = -1.2   # rad (ramię w górę)
KOLANO = 0.30            # rad barku, od którego zaczyna się hamowanie
STOL = 0.35              # rad barku — asymptota (stół)
SZER = 0.05              # rad, „miękkość” hamowania
K_DOL = KOLANO / math.radians(45)   # 0.382: liniowo do 45° dłoni
GRIPPER_MAX = 0.035      # m


def clip(x, lo, hi):
    return max(lo, min(hi, x))


def bark(theta_deg):
    th = math.radians(theta_deg)
    if th <= 0:                                   # palce w górę → ramię w górę
        return max(SHOULDER_UP_LIM, 1.15 * th)
    x = K_DOL * th                                # palce w dół → ramię w dół
    if x <= KOLANO:
        return x
    return STOL - SZER * math.exp(-(x - KOLANO) / SZER)   # płynne hamowanie przy stole


def mapuj(phi_deg, theta_deg, z):
    """Zwraca (q_base, q_shoulder, gripper)."""
    q_base = clip(1.5 * math.radians(phi_deg), -BASE_LIM, BASE_LIM)
    return q_base, bark(theta_deg), clip(GRIPPER_MAX * z, 0.0, GRIPPER_MAX)


if __name__ == '__main__':   # szybki test z tabelą z Notion
    for t in (10, 30, 45, 50, 60, 90):
        print(f'palce w dół {t:>2}° → bark {math.degrees(bark(t)):5.1f}°')
