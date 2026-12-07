"""Branch weights of the contingency MPC from the forecast's mode probabilities (5/12/2026, numpy only, no ROS).

The learned forecaster gives each build the probabilities of the arm's modes (go on, stop, turn back) straight from
a softmax: uncalibrated, and free to swing from one frame to the next. With 3 branches the closed-loop replays
(batch6, 5/12) showed part of the oracle's anticipation (test_hard: time < 0.2 m 2.6 -> 1.8 %, oracle 1.3) but
+7 points of plan jumps on both bags and a more nervous arm far from the person, which the oracle does not have.
The weights only price the branches' tracking: every branch keeps its own distance rows whatever its weight, so
what is done here moves the plan's cost, never its safety. Four steps, each optional:

    temperature   p_i ∝ p_i^(1/T)               = softmax(logits / T): T > 1 flattens an overconfident model
    filter        f_i += α_i (p_i − f_i)         α from tau_rise when p_i grows, tau_fall when it shrinks: a mode
                                                 that becomes likely enters fast, one that fades leaves slowly
    saturation    the modes whose forecast stays farther than sat_distance from the plan share their weight
                  equally (Chen et al., RA-L 2022, Branch MPC: a safety function saturated so that all the safe
                  scenarios get a similar probability): a swap between two harmless modes does not move the plan
    quantisation  floor, then steps of `quantum`: the Hessian cache of MPCProblem (keyed on the weights) hits again

The lead branch (the one the next build linearises along and whose common inputs it keeps) follows the filtered
probabilities with hysteresis: it changes only when another mode beats it by switch_margin.

References: Chen, Rosolia, ..., Ames, "Interactive multi-modal motion planning with Branch Model Predictive
Control", RA-L 2022; Guo et al., "On calibration of modern neural networks", ICML 2017 (temperature scaling).
"""
from __future__ import annotations

import dataclasses
import math
from typing import Optional

import numpy as np


@dataclasses.dataclass
class BranchWeightsParams:
    enabled: bool = False
    temperature: float = 1.0      # T of p^(1/T); 1 = the model's probabilities
    tau_rise: float = 0.0         # [s] time constant of a growing probability (0 = no filter)
    tau_fall: float = 0.0         # [s] time constant of a shrinking one (0 = no filter)
    sat_distance: float = 0.0     # [m] a mode farther than this from the plan is harmless (0 = no saturation)
    quantum: float = 0.0          # step of the weights (0 = none)
    floor: float = 0.05           # minimum weight of a branch (the QP's Hessian on its inputs)
    switch_margin: float = 0.0    # the lead branch changes when another mode's filtered probability beats it by this


class BranchWeights:
    """The weights of one arm's modes, kept across builds (one instance per tracked arm)."""

    def __init__(self, params: BranchWeightsParams, n_modes: int):
        self.p = params
        self.n = int(n_modes)
        self.reset()

    def reset(self) -> None:
        self.filtered: Optional[np.ndarray] = None
        self.t_last: Optional[float] = None
        self.lead = 0
        self.weights = np.full(self.n, 1.0 / self.n)
        self.switches = 0          # lead changes since the last summary
        self.saturated = 0         # builds with the saturation in force since the last summary

    def _alpha(self, tau: float, dt: float) -> float:
        return 1.0 if tau <= 0.0 else 1.0 - math.exp(-max(dt, 0.0) / tau)

    def update(self, t: float, probabilities, mode_distance=None) -> np.ndarray:
        """t [s], the modes' probabilities (n,) and, optionally, each mode's smallest predicted distance from the
        plan [m] (n,). Returns the branch weights (n,), summing to 1; self.lead is the lead branch."""
        p = np.clip(np.asarray(probabilities, dtype=np.float64), 1e-9, None)
        if self.p.temperature != 1.0:
            p = p ** (1.0 / self.p.temperature)
        p = p / p.sum()
        if self.filtered is None or self.t_last is None or t <= self.t_last:
            f = p.copy()
        else:
            dt = t - self.t_last
            a_up, a_down = self._alpha(self.p.tau_rise, dt), self._alpha(self.p.tau_fall, dt)
            f = self.filtered + np.where(p > self.filtered, a_up, a_down) * (p - self.filtered)
            f = f / f.sum()
        self.filtered, self.t_last = f, t

        # Lead branch: hysteresis on the filtered probabilities
        best = int(np.argmax(f))
        if best != self.lead and f[best] > f[self.lead] + self.p.switch_margin:
            self.lead = best
            self.switches += 1

        w = f.copy()
        if self.p.sat_distance > 0.0 and mode_distance is not None:
            safe = np.asarray(mode_distance, dtype=np.float64) > self.p.sat_distance
            if safe.sum() >= 2:
                w[safe] = w[safe].mean()
                self.saturated += 1
        w = self._floor(w / w.sum())
        if self.p.quantum > 0.0:
            q = self.p.quantum
            w = np.maximum(np.round(w / q) * q, self.p.floor)
            # Back to a sum of 1 on the largest weight (it stays the largest: the rest is at most n·q/2 off)
            w[int(np.argmax(w))] += 1.0 - w.sum()
        self.weights = w
        return w

    def _floor(self, w: np.ndarray) -> np.ndarray:
        """w (summing to 1) with every weight ≥ floor, exactly: the ones below it are raised to it and the others
        scaled down to fill the rest (a floor-then-renormalise left them slightly below)."""
        low = np.zeros(len(w), dtype=bool)
        for _ in range(len(w)):
            new_low = low | (w < self.p.floor)
            if new_low.sum() == len(w):
                return np.full(len(w), 1.0 / len(w))
            rest = 1.0 - self.p.floor * new_low.sum()
            w = np.where(new_low, self.p.floor, w * rest / w[~new_low].sum())
            if (new_low == low).all():
                break
            low = new_low
        return w

    def summary(self) -> str:
        out = f'lead {self.lead} ({self.switches} switches, saturated {self.saturated})'
        self.switches = self.saturated = 0
        return out
