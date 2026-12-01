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
        d = e.demand
        total = sum(d.get(k, 0) for k in ("consumption", "investment", "government", "exports")) - d.get("imports", 0)
        if total > 0:
            row["share_consumption"] = d["consumption"] / total
            row["share_investment"] = d["investment"] / total
            row["share_government"] = d["government"] / total
            row["share_net_exports"] = (d["exports"] - d["imports"]) / total
        if not hasattr(self, "gdp0"):
            self.gdp0 = max(e.gdp, 1e-9)
        row["gdp_index"] = e.gdp / self.gdp0 * 100
        row["gdp_nominal"] = e.gdp * e.price_level
        emp = sim._sector_employment()
        n_emp = max(sum(emp.values()), 1)
        for s, c in emp.items():
            row[f"emp_{s}"] = c / n_emp
        row["consensus"] = 1 - sim.metrics.get("dispersion", 0.0)
        for k, v in sim.metrics.get("consensus_by_issue", {}).items():
            row[f"consensus_{k}"] = v
        for k, v in sim.metrics.get("concern_by_issue", {}).items():
            row[f"concern_{k}"] = v
        wl = getattr(sim, "wealth", None)
        if wl is not None:
            row.update(wl.metrics)
        ds = getattr(sim, "districts", None)
        if ds is not None:
            for k, v in ds.stats.items():
                row[f"d_{k}"] = float(v)
            row["displaced"] = sim.stats.get("displaced", 0)
        mv = getattr(sim, "movements", None)
        if mv is not None:
            row.update(mv.metrics(sim))
            row["political_violence"] = sim.stats.get("political_violence", 0)
        pw = getattr(sim, "power", None)
        if pw is not None:
            row.update({f"pw_{k}": v for k, v in pw.metrics.items()})
            tot = float(pw.raised_year.sum())
            for i, p in enumerate(sim.politics.parties):
                if i < len(pw.raised_year):
                    row[f"funds_{p.short}"] = float(pw.raised_year[i] / tot) if tot > 0 else 0.0
        for k, v in getattr(e, "income_sources", {}).items():
            row[f"income_{k}"] = v
        mk = getattr(sim, "markets", None)
        if mk is not None:
            for p in mk.products:
                if p.active or p.share > 0:
                    row[f"mshare_{p.id}"] = p.share
            row["green_adoption"] = mk.green
        media = getattr(sim, "media", None)
        if media is not None:
            for k, v in media.audience_shares(sim).items():
                row[f"media_{k}"] = v
        mood = sim.metrics.get("mood_index")
        if mood is not None:
            row["mood_index"] = mood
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
