from __future__ import annotations

import numpy as np

from politics.leaders import AGENDAS, new_leader

INSTITUTIONS = ["press_freedom", "judicial_independence", "election_integrity", "civil_liberties"]
INST_LABELS = {"press_freedom": "Press freedom", "judicial_independence": "Independent courts",
               "election_integrity": "Fair elections", "civil_liberties": "Civil liberties"}

# Escalating power grabs an authoritarian leader attempts while in government.
POWER_GRABS = [  # (institution, damage, what happens, what was attempted)
    ("press_freedom", 0.12, "takes over the public broadcaster and attacks 'enemy' journalists", "take over the public broadcaster"),
    ("judicial_independence", 0.14, "packs the supreme court with loyalists", "pack the supreme court"),
    ("election_integrity", 0.12, "replaces the election commission and redraws districts", "rig the election commission"),
    ("civil_liberties", 0.12, "declares emergency powers and restricts public assembly", "grab emergency powers"),
    ("press_freedom", 0.15, "shuts down independent newspapers", "shut down independent newspapers"),
    ("civil_liberties", 0.12, "jails opposition activists", "jail opposition activists"),
    ("election_integrity", 0.3, "postpones elections indefinitely", "postpone the elections"),
]


class Regime:
    """Democracy as four institutions (0..1). Authoritarian leaders erode them; free societies rebuild them.

    Effects: below 0.5 the regime is not democratic - governments no longer fall to protests, protests are
    repressed (fear), elections are rigged (incumbent bonus) and may be suspended; scandals are harder to expose.
    """

    def __init__(self, sim):
        start = float(sim.cfg["politics"].get("initial_democracy", 0.85))
        self.inst = {k: start for k in INSTITUTIONS}
        self.elections_suspended = False
        self.corruption = 0.0
        self.last_grab = -999
        self.revolution_months = 0

    @property
    def index(self) -> float:
        return float(np.mean(list(self.inst.values())))

    def label(self) -> str:
        d = self.index
        return "Full democracy" if d >= 0.75 else "Flawed democracy" if d >= 0.55 else "Hybrid regime" if d >= 0.35 else "Authoritarian"

    def is_democratic(self) -> bool:
        return self.index >= 0.5 and not self.elections_suspended

    def fraud_bonus(self) -> float:
        return 2.0 * max(0.6 - self.inst["election_integrity"], 0)

    def fear(self) -> float:
        return float(np.clip((0.55 - self.inst["civil_liberties"]) * 1.2, 0, 0.6))

    # ------------------------------------------------------------------ monthly
    def step(self, sim) -> None:
        pol, rng = sim.politics, sim.rng
        civic = sim.society.indicators.get("civic", 0.35)
        gov_leaders = [pol.parties[c].leader for c in pol.coalition]
        pm = pol.parties[pol.pm].leader if pol.pm >= 0 else None
        seats = np.array([p.seats for p in pol.parties], dtype=float)
        total = max(seats.sum(), 1)

        # corruption: corrupt leaders in government skim in proportion to their party's weight
        corruption = 0.0
        for c in pol.coalition:
            ld = pol.parties[c].leader
            if ld.agenda == "corrupt":
                w = seats[c] / max(seats[pol.coalition].sum(), 1)
                corruption += 0.08 * w * (1.3 - self.inst["judicial_independence"] * 0.6)
                ld.skimmed += 0.08 * w * sim.econ.fiscal.get("programs", 0) / 12 / sim.econ.price_level * 0.05
                ld.suspicion += 0.004
        self.corruption += 0.1 * (corruption - self.corruption)

        # authoritarian power grabs (only the head of government can attempt them)
        if pm is not None and pm.agenda == "authoritarian":
            crisis = bool({s.kind for s in sim.shocks.active} & {"war", "pandemic", "refugees", "crime_wave"})
            strength = seats[pol.pm] / total * 2
            p = 0.06 * strength * (1.8 if crisis else 1.0) * (1.4 if pol.approval > 0.55 else 1.0)
            if sim.month - self.last_grab > 4 and rng.random() < p and pm.grabs < len(POWER_GRABS):
                self._attempt_grab(sim, pm, civic)
        elif not any(ld.agenda == "authoritarian" for ld in gov_leaders):
            # democratic recovery: civil society and courts slowly rebuild institutions
            for k, v in self.inst.items():
                self.inst[k] = min(0.92, v + 0.004 * (0.92 - v) * (0.6 + civic) * (1.0 if v > 0.3 else 0.4))
            if self.elections_suspended and self.inst["election_integrity"] > 0.4:
                self.elections_suspended = False
                pol.next_election = sim.month + 6
                sim.add_event("government", "Elections are restored; a vote is scheduled in six months.")
        self._exposures(sim)

    def _attempt_grab(self, sim, pm, civic) -> None:
        pol, rng = sim.politics, sim.rng
        self.last_grab = sim.month
        inst, size, text, attempt = POWER_GRABS[pm.grabs]
        partners_honest = sum(pol.parties[c].seats for c in pol.coalition if c != pol.pm and pol.parties[c].leader.agenda != "authoritarian")
        resistance = (0.4 * self.inst["judicial_independence"] + 0.15 * self.inst["press_freedom"] + 0.3 * civic
                      + 0.5 * partners_honest / max(sum(p.seats for p in pol.parties), 1) - 0.35
                      - (0.15 if pol.approval > 0.55 else 0.0))
        pm.suspicion += 0.08
        party = pol.parties[pol.pm].short
        if rng.random() < np.clip(resistance, 0.05, 0.9):
            sim.add_event("government", f"🛡️ Courts and parliament block an attempt by {pm.name} ({party}) to {attempt}.")
            pm.suspicion += 0.1
            return
        pm.grabs += 1
        self.inst[inst] = max(0.02, self.inst[inst] - size)
        sim.add_event("government", f"⚠️ {pm.name} ({party}) {text}. Democracy index {self.index:.2f} ({self.label()}).")
        if "postpones elections" in text:
            self.elections_suspended = True
            pol.next_election = 10 ** 9

    def _exposures(self, sim) -> None:
        pol, rng = sim.politics, sim.rng
        press, courts = self.inst["press_freedom"], self.inst["judicial_independence"]
        for p_i, party in enumerate(pol.parties):
            ld = party.leader
            if ld.agenda == "honest" or ld.exposed:
                continue
            in_gov = p_i in pol.coalition
            p = (0.006 if in_gov else 0.002) * (0.2 + press) * (0.3 + courts) + 0.02 * ld.suspicion * press
            if rng.random() < p:
                self.expose(sim, p_i)

    def expose(self, sim, p_i: int) -> None:
        pol, rng, pop = sim.politics, sim.rng, sim.pop
        party = pol.parties[p_i]
        ld = party.leader
        ld.exposed = True
        crime = AGENDAS[ld.agenda]["crime"]
        sim.add_event("government", f"🔎 Investigation reveals that {ld.name}, leader of the {party.name}, {crime}.")
        sup = pop.alive_idx()
        sup = sup[pop.party[sup] == p_i]
        pop.loyalty[sup] *= 0.6
        in_gov = p_i in pol.coalition
        if in_gov:
            sim.shocks.trigger(sim, "scandal", intensity=1.3 if ld.agenda == "authoritarian" else 1.0)
        if self.is_democratic():
            pol.replace_leader(sim, p_i, reason="resigns in disgrace")
            if in_gov and len(pol.coalition) > 1 and rng.random() < 0.4:
                sim.add_event("government", "Coalition partners walk out; snap election called.")
                pol.hold_election(sim)
        else:
            self.inst["press_freedom"] = max(0.02, self.inst["press_freedom"] - 0.05)
            sim.add_event("government", f"The regime denies everything and arrests the journalists behind the story.")

    # ------------------------------------------------------------------ protests in non-democracies
    def handle_mass_protest(self, sim, size: float, months: int, label: str) -> None:
        """Called by the protest model while a large protest runs in a non-democratic regime."""
        pol, rng, pop = sim.politics, sim.rng, sim.pop
        if size > 0.05 and rng.random() < 0.3:
            part = pop.alive_idx()
            part = part[pop.protesting[part] >= 0]
            pop.trust[part] = np.clip(pop.trust[part] - 0.1, 0, 1)
            self.inst["civil_liberties"] = max(0.02, self.inst["civil_liberties"] - 0.02)
            sim.add_event("government", f"🚔 Security forces crack down on protests {label}; hundreds arrested.")
        if size > 0.1 and months >= 3:
            self.revolution_months += 1
            if rng.random() < 0.08 * self.revolution_months * (1 - self.index):
                self.revolution(sim, label)
        else:
            self.revolution_months = max(0, self.revolution_months - 1)

    def revolution(self, sim, label: str) -> None:
        pol = sim.politics
        old = pol.parties[pol.pm]
        sim.add_event("government", f"🔥 Revolution: mass protests {label} topple the {old.name} regime of {old.leader.name}.")
        for k in self.inst:
            self.inst[k] = max(self.inst[k], 0.6)
        self.elections_suspended = False
        self.revolution_months = 0
        old.leader.exposed = True
        pop = sim.pop
        sup = pop.alive_idx()
        sup = sup[pop.party[sup] == pol.pm]
        pop.loyalty[sup] *= 0.4
        pol.replace_leader(sim, pol.pm, reason="flees the country")
        pol.hold_election(sim)

    def snapshot(self) -> dict:
        return dict(index=round(self.index, 3), label=self.label(), democratic=self.is_democratic(),
                    institutions={k: round(v, 3) for k, v in self.inst.items()}, labels=INST_LABELS,
                    elections_suspended=self.elections_suspended, corruption=round(self.corruption, 3))
