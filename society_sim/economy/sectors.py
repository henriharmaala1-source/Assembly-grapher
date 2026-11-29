from __future__ import annotations

import numpy as np


class Sectors:
    def __init__(self, cfg: dict):
        sc = cfg["sectors"]
        self.names = list(sc.keys())
        self.S = len(self.names)
        self.public = self.names.index("public")
        self.private = np.array([i for i in range(self.S) if i != self.public])
        get = lambda key: np.array([float(sc[s][key]) for s in self.names])
        self.base_prod = get("productivity")
        self.labor_share = get("labor_share")
        self.min_edu = get("min_edu").astype(int)
        self.tech_growth = get("tech_growth")
        self.demand_share = get("demand_share")
        self.demand_trend = get("demand_trend")
        self.pollution = get("pollution")
        self.tech = np.ones(self.S)
        self.edu_mult = np.array(cfg["economy"]["edu_mult"], dtype=float)

    def shares(self) -> np.ndarray:
        s = self.demand_share.copy()
        s[self.public] = 0
        return s / s.sum()

    def drift(self, months: float = 1) -> None:
        self.demand_share *= np.exp(self.demand_trend * months / 12)
        priv = self.private
        self.demand_share[priv] /= self.demand_share[priv].sum()

    def worker_multiplier(self, pop, idx: np.ndarray, edu_quality: float) -> np.ndarray:
        """Individual productivity multiplier: education, skill, experience."""
        age = pop.age[idx]
        exp_f = 0.82 + 0.18 * np.clip((age - 18) / 22, 0, 1) - 0.06 * np.clip((age - 58) / 10, 0, 1)
        return self.edu_mult[pop.education[idx]] * edu_quality ** 0.5 * pop.skill[idx] * exp_f
