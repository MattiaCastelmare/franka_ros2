"""Speed-and-separation-monitoring math, ISO 10218-2:2025 Annex L: :func:`stopping_distance` (S_r + S_s),
:func:`protective_separation` (S_p), :func:`ssm_speed_cap` (the exact inversion of S_p in v_r) and :func:`pfl_speed`
(v_PFL from Annex M). Pure numpy, one implementation for the row builder, the monitor and the scripts.

Annex L gives the STRUCTURE [S]:  S_p = S_h + S_r + S_s + C + Z_d + Z_r. The closed forms assume constant v_h,
constant v_r during T_r and constant deceleration a_s during T_s = v_r/a_s [E]; the inversion is exact for these
closed forms, not for the standard's integrals [E]. S_s = v_r²/(2·a_s) is conservative only with a_s the MINIMUM
measured deceleration over the Annex H grid (scripts/iso_constants_measure.py stop).

These are bounds, not a safety function: they cannot make the single-channel chain reach PL d / SIL 2 (SAFETY.md).
"""

from __future__ import annotations

import numpy as np

__all__ = ['stopping_distance', 'protective_separation', 'ssm_speed_cap',
           'pfl_speed']


def stopping_distance(v_r, *, t_r, a_s) -> float:
    """[m] ``S_r + S_s``, how far the robot travels once a trip is decided:

        S_r = v_r · t_r,   S_s = v_r² / (2·a_s)

    ``v_r`` [m/s] toward the obstacle, clamped at >= 0; ``t_r`` [s] reaction time; ``a_s`` [m/s²] realised
    deceleration, > 0. [E] model, [S] terms.
    """
    v = max(float(v_r), 0.0)
    a = max(float(a_s), 1e-9)
    return float(v * float(t_r) + v * v / (2.0 * a))


def protective_separation(v_r, v_h, *, t_r, a_s, c, z_d, z_r) -> float:
    """[m] the protective separation distance:

        T_s = v_r / a_s,  S_h = v_h·(t_r + T_s),  S_r = v_r·t_r,  S_s = v_r²/(2·a_s)
        S_p = S_h + S_r + S_s + C + Z_d + Z_r

    ``C`` is the ISO 13855:2024 intrusion distance (a function of the device's detection capability), ``Z_d`` /
    ``Z_r`` the sensing and robot position uncertainties [m]. Both speeds [m/s] clamped at >= 0. [S] structure, [E]
    closed form.
    """
    v = max(float(v_r), 0.0)
    h = max(float(v_h), 0.0)
    a = max(float(a_s), 1e-9)
    t = float(t_r)
    s_h = h * (t + v / a)
    s_r = v * t
    s_s = v * v / (2.0 * a)
    return float(s_h + s_r + s_s + float(c) + float(z_d) + float(z_r))


def ssm_speed_cap(d, v_h, *, t_r, a_s, c, z_d, z_r, v_max) -> float:
    """[m/s] the largest robot speed TOWARD the obstacle that keeps ``d >= S_p`` (exact inversion in ``v_r``). With
    ``b = a·t_r + v_h``:

        disc = b² + 2·a·(d − c − z_d − z_r − v_h·t_r),   v = sqrt(disc) − b   (0.0 when disc <= 0: stop region)

    ``d <= c + z_d + z_r`` short-circuits to 0.0 first (the quadratic would return a float epsilon there, read as
    "creep allowed"). Returns ``min(v, v_max)`` floored at 0. [E].
    """
    # The irreducible part of S_p. Inside it no positive speed can satisfy the
    # requirement, and the quadratic below already says so — but only to within
    # a float epsilon (sqrt(b*b) - b is 1e-17, not 0, at exactly the boundary).
    # Tested as EXACTLY 0.0 because a cap of 1e-17 reads as "creep allowed" to
    # every consumer, and the stop region must not be a creep region.
    floor = float(c) + float(z_d) + float(z_r)
    if not np.isfinite(d) or float(d) <= floor:
        return 0.0
    a = max(float(a_s), 1e-9)
    h = max(float(v_h), 0.0)
    t = float(t_r)
    b = a * t + h
    disc = b * b + 2.0 * a * (float(d) - float(c) - float(z_d) - float(z_r) - h * t)
    if not np.isfinite(disc) or disc <= 0.0:
        return 0.0
    v = float(np.sqrt(disc)) - b
    if not np.isfinite(v) or v <= 0.0:
        return 0.0
    return float(min(v, float(v_max)))


def pfl_speed(f_max, k_body, m_robot, m_human) -> float:
    """[m/s] the power-and-force-limited speed (ISO 10218-2:2025 Annex M [S]):

        mu = 1 / (1/m_human + 1/m_robot),   v_PFL = f_max / sqrt(mu · k_body),   m_robot = M/2 + payload

    Example (the regression pin): hands and fingers, quasi-static, FR3 without payload: F_max 140 N, k 75000 N/m,
    m_H 0.6 kg, m_R 8.9 kg → mu 0.562 kg, v_PFL 0.682 m/s. The QUASI-STATIC limit [E], per BODY REGION (the binding
    one is the smallest reachable), and a calculation only: claiming PFL needs force/pressure MEASUREMENT (clause
    6.3.3, Annex N) [R].

    Args:
        f_max: permissible force [N]; k_body: spring constant [N/m] (not the tabulated N/mm);
        m_robot: effective robot mass [kg]; m_human: effective body-region mass [kg].
    """
    m_r = max(float(m_robot), 1e-9)
    m_h = max(float(m_human), 1e-9)
    mu = 1.0 / (1.0 / m_h + 1.0 / m_r)
    return float(float(f_max) / np.sqrt(mu * max(float(k_body), 1e-9)))
