from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np


@dataclass
class Party:
    name: str
    short: str
    color: str
    platform: np.ndarray
    seats: int = 0
    vote_share: float = 0.0
    poll: float = 0.0
    history: list = field(default_factory=list)
    leader: object = None

    def to_dict(self, reveal: bool = False) -> dict:
        return dict(name=self.name, short=self.short, color=self.color, platform=self.platform.round(3).tolist(),
                    seats=self.seats, vote_share=self.vote_share, poll=self.poll,
                    leader=self.leader.public(reveal) if self.leader is not None else None)


def load_parties(cfg: dict) -> list[Party]:
    return [Party(p["name"], p["short"], p["color"], np.array(p["platform"], dtype=float)) for p in cfg["parties"]]


def weighted_distance(X: np.ndarray, sal: np.ndarray, platforms: np.ndarray) -> np.ndarray:
    """Salience-weighted L1 distance between each agent (rows) and each party platform (cols)."""
    d = np.abs(X[:, None, :] - platforms[None, :, :])
    return (d * sal[:, None, :]).sum(axis=2) / np.maximum(sal.sum(axis=1, keepdims=True), 1e-9)


def adapt_platforms(sim, results_shares: np.ndarray | None = None, prev_shares: np.ndarray | None = None) -> None:
    """After an election parties move toward their own supporters (keeps them distinct), and
    parties that lost votes also edge toward the national median voter."""
    pop, parties = sim.pop, sim.politics.parties
    adults = pop.adults_idx(sim.cfg["politics"]["voting_age"])
    if len(adults) == 0:
        return
    median = np.median(pop.issues[adults], axis=0)
    for p_i, party in enumerate(parties):
        sup = adults[pop.party[adults] == p_i]
        if len(sup) >= 3:
            party.platform += 0.15 * (pop.issues[sup].mean(axis=0) - party.platform)
        if results_shares is not None and prev_shares is not None and results_shares[p_i] < prev_shares[p_i] - 0.01:
            party.platform += 0.06 * (median - party.platform)
        np.clip(party.platform, -1, 1, out=party.platform)
