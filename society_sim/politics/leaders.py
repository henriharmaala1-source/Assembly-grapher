from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from agents.personas import random_name

# A leader's agenda is secret. Only exposure (free press + independent courts) reveals it.
AGENDAS = {
    "honest": dict(label="Honest", desc="Governs by the party platform."),
    "corrupt": dict(label="Corrupt", desc="Skims public money: spending achieves less, the leader gets rich.",
                    crime="has been embezzling public funds"),
    "captured": dict(label="Captured by donors", desc="Quietly tilts policy toward wealthy donors (lower top and corporate taxes).",
                     crime="took secret payments from wealthy donors to shape tax policy"),
    "authoritarian": dict(label="Authoritarian", desc="Seeks to dismantle checks and balances and stay in power.",
                          crime="was plotting to dismantle democratic institutions"),
}


@dataclass
class Leader:
    name: str
    party: int
    age: float
    charisma: float
    competence: float
    agenda: str
    since_month: int
    exposed: bool = False
    suspicion: float = 0.0
    skimmed: float = 0.0
    grabs: int = 0
    sex: str = "male"
    planted: bool = False
    ideas: str = ""

    def public(self, reveal: bool) -> dict:
        show = reveal or self.exposed
        return dict(name=self.name, age=round(self.age), charisma=round(self.charisma, 2),
                    sex=getattr(self, "sex", "male"), planted=getattr(self, "planted", False), ideas=getattr(self, "ideas", ""),
                    competence=round(self.competence, 2), since_month=self.since_month,
                    agenda=self.agenda if show else None,
                    agenda_label=AGENDAS[self.agenda]["label"] if show else "Unknown",
                    exposed=self.exposed, suspicion=round(self.suspicion, 2) if show else None,
                    skimmed=round(self.skimmed, 1) if show else None)


def new_leader(sim, party: int) -> Leader:
    rng = sim.rng
    odds = sim.cfg["politics"].get("secret_agenda", {"corrupt": 0.12, "captured": 0.08, "authoritarian": 0.06})
    r, agenda, acc = rng.random(), "honest", 0.0
    for k, p in odds.items():
        acc += p
        if r < acc:
            agenda = k
            break
    sex = int(rng.integers(2))
    return Leader(name=random_name(rng, sex), party=party, age=float(rng.uniform(40, 64)),
                  charisma=float(np.clip(rng.beta(2.5, 2.5) + (0.1 if agenda == "authoritarian" else 0), 0, 1)),
                  competence=float(np.clip(rng.beta(3, 2.5), 0, 1)), agenda=agenda, since_month=sim.month,
                  sex="female" if sex == 1 else "male")
