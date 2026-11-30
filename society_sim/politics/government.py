from __future__ import annotations

import numpy as np

from politics import elections
from politics.leaders import new_leader
from politics.parties import adapt_platforms, load_parties, weighted_distance
from politics.policy import LEVERS, clamp, describe_change, platform_to_policy
from sim.constants import UNEMPLOYED


class Politics:
    def __init__(self, sim):
        self._sim = sim
        self.pc = sim.cfg["politics"]
        self.parties = load_parties(sim.cfg)
        self.coalition: list[int] = []
        self.pm: int = -1
        self.formed_month = 0
        self.approval = 0.5
        self.target_policy: dict = dict(sim.policy)
        self.manual: dict = {}
        self.next_election = self.pc["election_interval_months"]
        self.elections: list[dict] = []
        self.polls = np.zeros(len(self.parties))
        self.consolidation = 0.0
        self.months_in_power = np.zeros(len(self.parties))
        for i, p in enumerate(self.parties):
            p.leader = new_leader(sim, i)

    # ----------------------------------------------------------- party identification
    def assign_party(self, i: int) -> None:
        sim = self._sim
        pop = sim.pop
        platforms = np.array([p.platform for p in self.parties])
        d = weighted_distance(pop.issues[i:i + 1], np.maximum(pop.salience_base[i:i + 1], 1e-3), platforms)[0]
        pop.party[i] = int(np.argmin(d + sim.rng.gumbel(0, 0.05, len(d))))

    def initialise(self, sim) -> None:
        pop = sim.pop
        adults = pop.adults_idx(self.pc["voting_age"])
        pop.salience[adults] = pop.salience_base[adults]
        for i in adults:
            self.assign_party(int(i))
        res = elections.run_election(sim)
        self._apply_result(sim, res, initial=True)

    # ----------------------------------------------------------- monthly step
    def replace_leader(self, sim, p_i: int, reason: str = "steps down") -> None:
        party = self.parties[p_i]
        old = party.leader
        party.leader = new_leader(sim, p_i)
        sim.add_event("government", f"{old.name} {reason}; {party.leader.name} becomes leader of the {party.name}.")

    def _leader_churn(self, sim) -> None:
        rng = sim.rng
        for i, p in enumerate(self.parties):
            ld = p.leader
            ld.age += 1 / 12
            tenure = sim.month - ld.since_month
            if (ld.age > 72 or tenure > 180) and rng.random() < 0.02 and not (i == self.pm and ld.agenda == "authoritarian" and not sim.regime.is_democratic()):
                self.replace_leader(sim, i, "retires")

    def step(self, sim) -> None:
        self._leader_churn(sim)
        sim.regime.step(sim)
        in_gov = np.zeros(len(self.parties), dtype=bool)
        in_gov[self.coalition] = True
        self.months_in_power = np.where(in_gov, self.months_in_power + 1, 0)
        self._satisfaction(sim)
        self._party_id_drift(sim)
        self.polls = elections.poll(sim)
        for p, share in zip(self.parties, self.polls):
            p.poll = float(share)
        self._move_policy(sim)
        sim.campaign.step(sim)
        if sim.month >= self.next_election and not sim.regime.elections_suspended:
            self.hold_election(sim)

    def hold_election(self, sim) -> None:
        if sim.regime.elections_suspended:
            sim.add_event("government", "The regime refuses to hold elections.")
            return
        res = elections.run_election(sim)
        self._apply_result(sim, res)

    def _apply_result(self, sim, res: dict, initial: bool = False) -> None:
        prev = np.array([p.vote_share for p in self.parties])
        for p, share, seats in zip(self.parties, res["shares"], res["seats"]):
            p.vote_share, p.seats = float(share), int(seats)
            p.history.append((sim.month, float(share), int(seats)))
        platforms = np.array([p.platform for p in self.parties])
        old_coalition = list(self.coalition)
        self.coalition = elections.form_coalition(platforms, res["seats"])
        self.pm = max(self.coalition, key=lambda c: res["seats"][c])
        self.formed_month = sim.month
        self.manual = {}
        self.next_election = sim.month + self.pc["election_interval_months"]
        names = ", ".join(f"{p.short} {s * 100:.1f}% ({n})" for p, s, n in zip(self.parties, res["shares"], res["seats"]))
        record = dict(month=sim.month, date=sim.date_str(), shares=res["shares"].round(4).tolist(),
                      seats=res["seats"].tolist(), turnout=res["turnout"], coalition=list(self.coalition))
        self.elections.append(record)
        gov = " + ".join(self.parties[c].short for c in self.coalition)
        if not initial:
            fraud = " Observers report widespread fraud." if sim.regime.fraud_bonus() > 0.1 else ""
            sim.add_event("election", f"Election: {names}. Turnout {res['turnout'] * 100:.0f}%.{fraud}")
            adapt_platforms(sim, res["shares"], prev)
            sim.campaign.after_election(sim)
            for i, p in enumerate(self.parties):
                lost = prev[i] - res["shares"][i]
                if lost > 0.03 and i not in self.coalition and sim.rng.random() < 0.5:
                    self.replace_leader(sim, i, "resigns after the defeat")
        else:
            sim.add_event("election", f"Starting parliament: {names}.")
        if sorted(old_coalition) != sorted(self.coalition) or initial:
            sim.add_event("government", f"New government: {gov}, led by {self.parties[self.pm].name}.")
        else:
            sim.add_event("government", f"Government {gov} continues.")
        self.target_policy = self._coalition_policy(res["seats"])
        changes = describe_change(sim.policy, self.target_policy, 0.08)
        if changes and not initial:
            sim.add_event("policy", "Programme: " + "; ".join(changes[:5]))
        if initial:
            sim.policy.update(clamp({k: 0.5 * sim.policy[k] + 0.5 * v for k, v in self.target_policy.items()}))

    def coalition_platform(self, seats=None) -> np.ndarray:
        seats = np.array([p.seats for p in self.parties]) if seats is None else seats
        idx = self.coalition
        w = seats[idx].astype(float)
        w = w / w.sum() if w.sum() > 0 else np.full(len(idx), 1 / len(idx))
        return (np.array([self.parties[c].platform for c in idx]) * w[:, None]).sum(axis=0)

    def _coalition_policy(self, seats) -> dict:
        return platform_to_policy(self.coalition_platform(np.asarray(seats)))

    # ----------------------------------------------------------- policy
    def _move_policy(self, sim) -> None:
        pol = sim.policy
        target = dict(self.target_policy)
        debt_ratio = sim.econ.fiscal.get("debt_ratio", 0.0)
        balance = sim.econ.fiscal.get("balance_ratio", 0.0)
        ceiling = self.pc["fiscal_ceiling"]
        if debt_ratio > ceiling or (debt_ratio > 0.6 and balance < -0.03):
            self.consolidation = min(self.consolidation + 0.01, 1.0)
        elif balance < -0.04:
            self.consolidation = min(self.consolidation + 0.004, 0.5)
        else:
            self.consolidation = max(self.consolidation - 0.004, 0.0)
        c = self.consolidation
        if c > 0:
            for k in ("income_tax_low", "income_tax_high", "vat", "corporate_tax"):
                target[k] += 0.04 * c
            for k in ("spend_education", "spend_health", "spend_security", "spend_environment", "spend_infrastructure"):
                target[k] *= 1 - 0.12 * c
            target["pension"] *= 1 - 0.08 * c
            target["unemployment_benefit"] *= 1 - 0.1 * c
        seats = np.array([p.seats for p in self.parties], dtype=float)
        gov_seats = max(seats[self.coalition].sum(), 1)
        for c in self.coalition:
            if self.parties[c].leader.agenda == "captured":
                w = seats[c] / gov_seats
                target["income_tax_high"] -= 0.08 * w
                target["corporate_tax"] -= 0.07 * w
                target["min_wage"] -= 0.05 * w
                target["unemployment_benefit"] -= 0.05 * w
        pw = getattr(sim, "power", None)
        if pw is not None:
            pw.lobby(sim, target)
        target.update(self.manual)
        target = clamp(target)
        rate = self.pc["policy_adjust_rate"]
        for k, v in target.items():
            if k in self.manual:
                pol[k] = v
            else:
                pol[k] += rate * (v - pol[k])

    def set_manual(self, sim, changes: dict) -> list[str]:
        applied = []
        for k, v in changes.items():
            if k not in LEVERS:
                continue
            v = float(np.clip(float(v), LEVERS[k]["lo"], LEVERS[k]["hi"]))
            self.manual[k] = v
            old = sim.policy[k]
            sim.policy[k] = v
            applied.extend(describe_change({k: old}, {k: v}, 0.0))
        if applied:
            sim.add_event("policy", "Manual policy change: " + "; ".join(applied))
        return applied

    # ----------------------------------------------------------- approval & party id
    def _satisfaction(self, sim) -> None:
        pop, econ = sim.pop, sim.econ
        adults = pop.adults_idx(self.pc["voting_age"])
        if len(adults) == 0 or not self.coalition:
            return
        prev = np.maximum(pop.prev_income[adults], 1e-3)
        personal = np.clip((pop.income[adults] - prev) / prev, -0.3, 0.3) * 2.5 - 0.5 * (pop.status[adults] == UNEMPLOYED)
        macro = (-4 * (econ.unemployment - 0.06) + 4 * (econ.growth - 0.015) - 3 * max(econ.inflation - 0.03, 0)
                 - 0.3 * max(econ.crime - 1, 0))
        gov_pos = self.coalition_platform()
        dist = weighted_distance(pop.issues[adults], pop.salience[adults], gov_pos[None, :])[:, 0]
        partisan = np.isin(pop.party[adults], self.coalition) * 0.5
        honeymoon = 0.4 * max(0, 1 - (sim.month - self.formed_month) / 12)
        competence = 0.6 * (self.parties[self.pm].leader.competence - 0.5) if self.pm >= 0 else 0.0
        honeymoon += competence - 0.8 * sim.regime.corruption
        fatigue = 0.06 * min(self.months_in_power[self.pm] / 12, 12) if self.pm >= 0 else 0.0
        z = 1.0 * personal + macro + partisan - 2.0 * (dist - 0.45) + 1.0 * (pop.trust[adults] - 0.5) + honeymoon - fatigue - 0.1 + sim.shocks.mods["approval"] - sim.society.approval_penalty
        sat = 1 / (1 + np.exp(-z))
        pop.satisfaction[adults] = sat
        pop.trust[adults] += 0.015 * (sat - pop.trust[adults]) + 0.005 * (econ.social_trust - pop.trust[adults])
        pop.trust[adults] += sim.shocks.mods["trust"]
        np.clip(pop.trust, 0.0, 1.0, out=pop.trust)
        self.approval = float(sat.mean())

    def _party_id_drift(self, sim) -> None:
        pop, rng = sim.pop, sim.rng
        adults = pop.adults_idx(self.pc["voting_age"])
        movers = adults[rng.random(len(adults)) < 0.03]
        if len(movers) == 0:
            return
        platforms = np.array([p.platform for p in self.parties])
        d = weighted_distance(pop.issues[movers], pop.salience[movers], platforms)
        best = d.argmin(axis=1)
        cur = np.where(pop.party[movers] >= 0, pop.party[movers], best)
        gain = d[np.arange(len(movers)), cur] - d[np.arange(len(movers)), best]
        switch = (gain > 0.15) & (rng.random(len(movers)) < 1 - pop.loyalty[movers])
        pop.party[movers[switch]] = best[switch]
        pop.loyalty[movers[switch]] = 0.2
        stay = ~switch
        pop.loyalty[movers[stay]] = np.minimum(pop.loyalty[movers[stay]] + 0.01, 1)

    def snapshot(self) -> dict:
        return dict(
            parties=[p.to_dict(getattr(self._sim, "reveal_secrets", False)) for p in self.parties],
            coalition=self.coalition, pm=self.pm,
            approval=self.approval, next_election=self.next_election, manual=list(self.manual.keys()),
            consolidation=self.consolidation,
        )
