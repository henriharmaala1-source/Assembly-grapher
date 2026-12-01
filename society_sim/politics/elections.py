from __future__ import annotations

import itertools

import numpy as np

from politics.parties import weighted_distance


def eligible_voters(sim) -> np.ndarray:
    pop, pc = sim.pop, sim.cfg["politics"]
    adults = pop.adults_idx(pc["voting_age"])
    citizen = (pop.immigrant[adults] == 0) | (sim.month - pop.arrival_month[adults] >= pc["citizenship_months"])
    return adults[citizen]


def vote_utilities(sim, voters: np.ndarray, noise: float = 0.15) -> tuple[np.ndarray, np.ndarray]:
    """Rule-based voting: issue proximity + party identification + retrospective economic voting."""
    pop, pol = sim.pop, sim.politics
    platforms = np.array([p.platform for p in pol.parties])
    dist = weighted_distance(pop.issues[voters], pop.salience[voters], platforms)
    U = -2.5 * dist
    own = pop.party[voters]
    has = own >= 0
    U[np.flatnonzero(has), own[has]] += 0.6 * pop.loyalty[voters[has]]
    if pol.coalition:
        retro = 0.9 * (pop.satisfaction[voters] - 0.5)
        U[:, pol.coalition] += retro[:, None]
    U -= 0.025 * np.minimum(pol.months_in_power / 12, 16)[None, :]
    U += 0.5 * (np.array([p.leader.charisma for p in pol.parties]) - 0.5)[None, :]
    U -= 0.4 * np.array([p.leader.exposed for p in pol.parties], dtype=float)[None, :]
    # new parties start unknown: a name-recognition handicap that fades over ~18 months
    U -= np.array([0.35 * max(0.0, 1 - (sim.month - getattr(p, "founded_month", -999)) / 18) for p in pol.parties])[None, :]
    if pol.coalition:
        U[:, pol.coalition] += sim.regime.fraud_bonus()
    pw = getattr(sim, "power", None)
    if pw is not None:
        U += pw.money_bonus(sim)[None, :]
    mv = getattr(sim, "movements", None)
    if mv is not None:
        B = mv.vote_bonus(sim, voters, U.shape[1])
        if B is not None:
            U += B
    camp = getattr(sim, "campaign", None)
    if camp is not None:
        U += camp.utility_bonus()[None, :]
    if noise > 0:
        U += sim.rng.gumbel(0, noise, U.shape)
    return U, dist


def poll(sim) -> np.ndarray:
    voters = eligible_voters(sim)
    n_p = len(sim.politics.parties)
    if len(voters) == 0:
        return np.full(n_p, 1 / n_p)
    U, _ = vote_utilities(sim, voters, noise=0.1)
    return np.bincount(U.argmax(axis=1), minlength=n_p) / len(voters)


def dhondt(votes: np.ndarray, seats: int, threshold: float) -> np.ndarray:
    total = votes.sum()
    ok = votes / max(total, 1) >= threshold
    alloc = np.zeros(len(votes), dtype=int)
    if not ok.any():
        ok[:] = True
    for _ in range(seats):
        q = np.where(ok, votes / (alloc + 1), -1)
        alloc[int(np.argmax(q))] += 1
    return alloc


def form_coalition(platforms: np.ndarray, seats: np.ndarray) -> list[int]:
    """Smallest ideologically compact majority; the largest party gets first try at forming."""
    total = seats.sum()
    largest = int(np.argmax(seats))
    best, best_score = None, np.inf
    n = len(seats)
    for size in range(1, n + 1):
        for combo in itertools.combinations(range(n), size):
            s = seats[list(combo)].sum()
            if s * 2 <= total or any(seats[c] == 0 for c in combo):
                continue
            w = seats[list(combo)] / s
            centre = (platforms[list(combo)] * w[:, None]).sum(axis=0)
            spread = float((np.abs(platforms[list(combo)] - centre).mean(axis=1) * w).sum())
            surplus = (s - total / 2) / total
            score = spread + 0.12 * (size - 1) + 0.3 * surplus - (0.25 if largest in combo else 0)
            if score < best_score:
                best, best_score = list(combo), score
    return best if best is not None else [largest]


def run_election(sim) -> dict:
    pop, pol, rng, pc = sim.pop, sim.politics, sim.rng, sim.cfg["politics"]
    voters = eligible_voters(sim)
    n_p = len(pol.parties)
    U, dist = vote_utilities(sim, voters)
    choice = U.argmax(axis=1)
    min_dist = dist.min(axis=1)
    wrank = np.argsort(np.argsort(pop.wealth[voters])) / max(len(voters) - 1, 1)
    turnout_p = np.clip(0.35 + 0.1 * (wrank - 0.5) + 0.3 * pop.trust[voters] + 0.06 * pop.education[voters]
                        + 0.25 * np.minimum(pop.age[voters], 70) / 70 + 0.15 * pop.loyalty[voters]
                        - 0.2 * (min_dist > 0.8), 0.15, 0.97)
    votes_mask = rng.random(len(voters)) < turnout_p
    cast = voters[votes_mask]
    ch = choice[votes_mask]
    votes = np.bincount(ch, minlength=n_p).astype(float)
    shares = votes / max(votes.sum(), 1)
    seats = dhondt(votes, pc["seats"], pc["threshold"])

    pop.last_vote[voters] = -1
    pop.last_vote[cast] = ch
    switch = pop.party[cast] != ch
    flip = switch & (rng.random(len(cast)) < 0.5 * (1 - pop.loyalty[cast]) + 0.15)
    pop.party[cast[flip]] = ch[flip]
    same = ~switch
    pop.loyalty[cast[same]] = np.minimum(pop.loyalty[cast[same]] + 0.05, 1)
    pop.loyalty[cast[flip]] = 0.25

    return dict(votes=votes, shares=shares, seats=seats, turnout=float(votes_mask.mean()) if len(voters) else 0.0,
                n_voters=int(len(voters)))
