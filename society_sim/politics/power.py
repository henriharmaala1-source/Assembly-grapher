"""Money and political power at the national level.

* Donations: richer supporters give to their party (capped by campaign-finance limits). Party war chests
  pay for campaigning, which shifts votes. Strict limits add public funding by vote share instead.
* Lobbying: the richest 10% push governments toward their own preferences on tax and welfare. The pull
  grows with wealth concentration, corruption and weak democracy, and shrinks with finance limits.
* Turnout: richer people vote more often (handled in elections).
The power report compares each group's share of the population with its share of the say.
"""
from __future__ import annotations

import numpy as np

from politics.policy import platform_to_policy
from sim.constants import CHILD, I_TAX, I_WEL

LOBBY_LEVERS = ("income_tax_low", "income_tax_high", "corporate_tax", "wealth_tax", "inheritance_tax", "min_wage",
                "unemployment_benefit", "campaign_finance_limits", "district_equalisation")


class Power:
    def __init__(self, sim):
        n = len(sim.politics.parties)
        self.funds = np.zeros(n)
        self.raised_year = np.zeros(n)
        self.spend = np.zeros(n)
        self.capture = 0.0
        self.pull: dict = {}
        self.metrics: dict = {}
        self.donor_top1 = self.donor_top10 = 0.0

    def _resize(self, sim) -> None:
        n = len(sim.politics.parties)
        if len(self.funds) < n:
            pad = n - len(self.funds)
            self.funds = np.concatenate([self.funds, np.zeros(pad)])
            self.raised_year = np.concatenate([self.raised_year, np.zeros(pad)])
            self.spend = np.concatenate([self.spend, np.zeros(pad)])

    def step(self, sim) -> None:
        pop, pol = sim.pop, sim.politics
        self._resize(sim)
        alive = pop.alive_idx()
        adults = alive[pop.status[alive] != CHILD]
        if len(adults) < 10:
            return
        aw = max(sim.econ.avg_wage, 1e-9)
        lim = sim.policy.get("campaign_finance_limits", 0.5)
        n_p = len(pol.parties)
        rank = np.argsort(np.argsort(pop.wealth[adults])) / max(len(adults) - 1, 1)

        # donations (per year: a small share of wealth above 3 average wages, more for the engaged and loyal)
        party = pop.party[adults]
        rich_part = np.maximum(pop.wealth[adults] - 3 * aw, 0)
        want = 0.006 * rich_part * (0.3 + pop.civic[adults] + pop.loyalty[adults]) + 0.002 * aw * pop.civic[adults]
        cap = aw * (0.03 + 2.0 * (1 - lim) ** 2)
        give = np.where(party >= 0, np.minimum(want, cap), 0.0) / 12
        pop.wealth[adults] -= give
        raised = np.bincount(np.maximum(party, 0), weights=give, minlength=n_p)[:n_p]
        public = lim * 0.0015 * aw * len(adults) / 12
        shares = np.array([p.vote_share for p in pol.parties])
        raised = raised + public * (shares / max(shares.sum(), 1e-9))
        self.funds[:n_p] += raised
        self.raised_year[:n_p] = 0.92 * self.raised_year[:n_p] + raised
        campaign = 0 < pol.next_election - sim.month <= 6
        self.spend[:n_p] = self.funds[:n_p] * (0.12 if campaign else 0.03)
        self.funds[:n_p] -= self.spend[:n_p]
        tot = give.sum()
        self.donor_top1 = float(give[rank >= 0.99].sum() / tot) if tot > 0 else 0.0
        self.donor_top10 = float(give[rank >= 0.9].sum() / tot) if tot > 0 else 0.0

        # lobbying: the richest 10%'s wealth-weighted view on tax and welfare pulls policy targets
        top = adults[rank >= 0.9]
        wt = np.maximum(pop.wealth[top], 0) + 1e-9
        self.lobby_pos = (pop.issues[top] * wt[:, None]).sum(axis=0) / wt.sum()
        top10 = sim.wealth.metrics.get("wealth_top10", 0.4)
        self.capture = float(np.clip(0.45 * top10 * (1 - 0.7 * lim) * (1 + 1.5 * max(0.0, 1 - sim.regime.index))
                                     * (1 + 2 * sim.regime.corruption), 0, 0.6))

        # who has the say: votes (turnout), money and local councils, by wealth group
        turnout = np.clip(0.35 + 0.3 * pop.trust[adults] + 0.06 * pop.education[adults] + 0.1 * (rank - 0.5)
                          + 0.25 * np.minimum(pop.age[adults], 70) / 70, 0.15, 0.97)
        ds = getattr(sim, "districts", None)
        g10, g50 = rank >= 0.9, rank < 0.5
        vote10, vote50 = turnout[g10].sum() / turnout.sum(), turnout[g50].sum() / turnout.sum()
        money10 = self.donor_top10
        money50 = float(give[g50].sum() / tot) if tot > 0 else 0.0
        local10 = ds.stats.get("voice_top10", 0.1) if ds else 0.1
        local50 = ds.stats.get("voice_bottom50", 0.5) if ds else 0.5
        say10 = 0.45 * vote10 + 0.2 * money10 + 0.2 * local10 + 0.15 * min(1.0, 0.1 + self.capture * 1.5)
        say50 = 0.45 * vote50 + 0.2 * money50 + 0.2 * local50 + 0.15 * max(0.0, 0.5 - self.capture)
        self.metrics = dict(power_top10=float(say10), power_bottom50=float(say50), vote_top10=float(vote10),
                            vote_bottom50=float(vote50), donations_top10=money10, donations_top1=self.donor_top1,
                            donations_bottom50=money50, capture=self.capture)

    def money_bonus(self, sim) -> np.ndarray:
        """Vote-utility bonus from campaign spending (share of all spending above an even split)."""
        self._resize(sim)
        n_p = len(sim.politics.parties)
        s = self.spend[:n_p] + self.funds[:n_p] * 0.02
        if s.sum() <= 0:
            return np.zeros(n_p)
        share = s / s.sum()
        return 0.7 * (share - 1 / n_p)

    def lobby(self, sim, target: dict) -> None:
        """Pull a government's policy targets toward what the wealthiest want."""
        if self.capture <= 0 or not hasattr(self, "lobby_pos"):
            return
        gov = sim.politics.coalition_platform().copy()
        gov[I_TAX], gov[I_WEL] = self.lobby_pos[I_TAX], self.lobby_pos[I_WEL]
        want = platform_to_policy(gov)
        want["campaign_finance_limits"] = 0.1
        want["district_equalisation"] = 0.15
        self.pull = {}
        for k in LOBBY_LEVERS:
            if k in target and k in want:
                delta = self.capture * (want[k] - target[k])
                target[k] += delta
                self.pull[k] = round(float(delta), 4)

    def report(self, sim) -> dict:
        from politics.policy import LEVERS
        self._resize(sim)
        PL = sim.econ.price_level
        parties = sim.politics.parties
        return dict(
            funds=[dict(party=p.short, color=p.color, funds=round(float(self.funds[i] / PL), 1),
                        raised=round(float(self.raised_year[i] / PL), 1)) for i, p in enumerate(parties)],
            money_bonus=[round(float(v), 3) for v in self.money_bonus(sim)],
            capture=round(self.capture, 3),
            pull=[dict(lever=LEVERS[k]["label"], delta=v, unit=LEVERS[k]["unit"]) for k, v in self.pull.items() if abs(v) > 1e-4],
            metrics={k: round(v, 4) for k, v in self.metrics.items()},
        )
