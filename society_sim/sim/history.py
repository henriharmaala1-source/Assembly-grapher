from __future__ import annotations

import csv
import io


class History:
    """One row per simulated month, stored column-wise for cheap chart deltas and CSV export."""

    def __init__(self):
        self.cols: dict[str, list] = {}
        self.length = 0

    def record(self, sim) -> None:
        e = sim.econ
        row = {
            "month": sim.month,
            "year": round(sim.cfg["start_year"] + sim.month / 12, 3),
            "population": sim.metrics.get("population", 0),
            "gdp": e.gdp,
            "gdp_per_capita": e.gdp / max(sim.metrics.get("population", 1), 1),
            "growth": e.growth,
            "unemployment": e.unemployment,
            "inflation": e.inflation,
            "policy_rate": e.policy_rate,
            "avg_real_wage": e.avg_wage / e.price_level,
            "gini_income": e.gini_income,
            "gini_wealth": e.gini_wealth,
            "approval": sim.politics.approval,
            "crime": e.crime,
            "social_trust": e.social_trust,
            "env_quality": e.env_quality,
            "debt_ratio": e.fiscal.get("debt_ratio", 0.0),
            "balance_ratio": e.fiscal.get("balance_ratio", 0.0),
            "tech": float(e.sectors.tech.mean()),
            "dispersion": sim.metrics.get("dispersion", 0.0),
            "bimodality": sim.metrics.get("bimodality", 0.0),
            "econ_axis": sim.metrics.get("econ_axis", 0.0),
            "social_axis": sim.metrics.get("social_axis", 0.0),
            "births": sim.stats.get("births", 0),
            "deaths": sim.stats.get("deaths", 0),
            "immigrants": sim.stats.get("immigrants", 0),
            "emigrants": sim.stats.get("emigrants", 0),
            "conversations": sim.stats.get("conversations", 0),
        }
        row["democracy"] = sim.regime.index
        row["corruption"] = sim.regime.corruption
        for k, v in sim.regime.inst.items():
            row[k] = v
        row["happiness"] = sim.society.indicators.get("happiness", 0.0)
        for k, v in sim.society.indicators.items():
            if k != "mean_trust":
                row[k] = v
        for p in sim.politics.parties:
            row[f"poll_{p.short}"] = p.poll
        for k, v in sim.policy.items():
            row[f"policy_{k}"] = v
        for k, v in row.items():
            col = self.cols.setdefault(k, [None] * self.length)
            col.append(round(float(v), 5) if isinstance(v, float) else v)
        self.length += 1
        for k, col in self.cols.items():
            if len(col) < self.length:
                col.append(None)

    def since(self, start: int) -> dict:
        return {k: v[start:] for k, v in self.cols.items()}

    def to_csv(self) -> str:
        buf = io.StringIO()
        w = csv.writer(buf)
        keys = list(self.cols)
        w.writerow(keys)
        for i in range(self.length):
            w.writerow([self.cols[k][i] for k in keys])
        return buf.getvalue()
