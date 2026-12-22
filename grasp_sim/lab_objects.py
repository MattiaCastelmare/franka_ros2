"""22/12/2026: the objects the user handed over in the lab (run 165731) for the twin, with their weight, and how each was held.
Sizes read on the D405 (pixels x distance; check: the phone 15.0 cm, the cards 8.6), what the hand hid and the masses estimated from the kind of
object (the user: under 300-400 g, the bottle up to 600). Used with GRASP_SIM_LAB_OFFERS (human/lab_offers.py)."""
_I = (1, 0, 0, 0)
_X = (0.7071, 0.7071, 0, 0)     # z axis -> -y


def _ring(r, half_h, wall, col, n=12):
    import math
    out = []
    for k in range(n):
        a = 2 * math.pi * k / n
        out.append(('box', (wall / 2, r * math.tan(math.pi / n), half_h), ((r - wall / 2) * math.cos(a), (r - wall / 2) * math.sin(a), 0.0),
                    (math.cos(a / 2), 0, 0, math.sin(a / 2)), col))
    return out


# name: (mass kg, posture, palm, (dimensions), parts)
LAB = {
    'l_cavalletto': (0.15, 'power', 'SIDE', (0.028, 0.028, 0.14), [('cylinder', (0.014, 0.055), (0, 0, -0.015), _I, (0.75, 0.75, 0.78, 1.0)),
                                                                  ('cylinder', (0.010, 0.015), (0, 0, 0.055), _I, (0.15, 0.15, 0.16, 1.0))]),
    'l_airpods': (0.056, 'cup', 'UP', (0.045, 0.060, 0.022), [('box', (0.0225, 0.030, 0.0110), (0, 0, 0), _I, (0.95, 0.95, 0.95, 1.0))]),
    'l_nastro': (0.20, 'cup', 'UP', (0.095, 0.095, 0.050), _ring(0.0475, 0.025, 0.010, (0.45, 0.30, 0.16, 1.0))),
    'l_telefono': (0.20, 'pinch', 'SIDE', (0.072, 0.009, 0.150), [('box', (0.036, 0.0045, 0.075), (0, 0, 0), _I, (0.06, 0.06, 0.08, 1.0))]),
    'l_bottiglia': (0.35, 'power', 'UP', (0.066, 0.066, 0.22), [('cylinder', (0.033, 0.080), (0, 0, -0.030), _I, (0.35, 0.80, 0.65, 1.0)),
                                                               ('cylinder', (0.020, 0.018), (0, 0, 0.068), _I, (0.35, 0.80, 0.65, 1.0)),
                                                               ('cylinder', (0.015, 0.012), (0, 0, 0.098), _I, (0.05, 0.20, 0.15, 1.0))]),
    'l_carte': (0.10, 'pinch', 'SIDE', (0.063, 0.020, 0.090), [('box', (0.0315, 0.010, 0.045), (0, 0, 0), _I, (0.75, 0.30, 0.15, 1.0))]),
    'l_penna': (0.015, 'pinch', 'SIDE', (0.010, 0.010, 0.140), [('cylinder', (0.005, 0.070), (0, 0, 0), _I, (0.70, 0.10, 0.12, 1.0))]),
    'l_tazza': (0.10, 'power', 'SIDE', (0.13, 0.085, 0.09), _ring(0.042, 0.045, 0.004, (0.85, 0.85, 0.85, 1.0)) + [
        ('cylinder', (0.040, 0.002), (0, 0, -0.043), _I, (0.85, 0.85, 0.85, 1.0)), ('box', (0.005, 0.004, 0.026), (0.070, 0, 0), _I, (0.85, 0.85, 0.85, 1.0)),
        ('box', (0.016, 0.004, 0.005), (0.056, 0, 0.026), _I, (0.85, 0.85, 0.85, 1.0)), ('box', (0.016, 0.004, 0.005), (0.056, 0, -0.026), _I, (0.85, 0.85, 0.85, 1.0))]),
    'l_palla': (0.06, 'cup', 'UP', (0.074, 0.074, 0.074), [('sphere', (0.0370,), (0, 0, 0), _I, (0.85, 0.10, 0.15, 1.0))]),
}
# the 11 offers of the run: (label, object, the way of holding it, time of the grasp in the bag - 1797955000 s)
OFFERS = [('cavalletto', 'l_cavalletto', 'pinch', 107.5), ('airpods_palmo', 'l_airpods', 'palm', 197.6), ('airpods_dita', 'l_airpods', 'onfingers', 203.8),
          ('nastro', 'l_nastro', 'end', 222.4), ('telefono', 'l_telefono', 'pinch', 282.2), ('bottiglia', 'l_bottiglia', 'fist_base', 328.2),
          ('carte', 'l_carte', 'pinch', 389.0), ('penna', 'l_penna', 'pinch', 423.0), ('tazza_corpo', 'l_tazza', 'fist', 482.2),
          ('tazza_manico', 'l_tazza', 'handle', 505.4), ('palla', 'l_palla', 'palm', 545.4)]


def objects():
    return {n: {'mass': m, 'posture': p, 'palm': pl, 'dimensions': d, 'table_only': True, 'parts': parts} for n, (m, p, pl, d, parts) in LAB.items()}
