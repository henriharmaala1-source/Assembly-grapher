from __future__ import annotations

import networkx as nx
import numpy as np


class SocialNetwork:
    """Region-aware small-world graph (Watts-Strogatz style) over adult agents.

    Links are mostly within a region and between people of similar age; a share of rewired links
    crosses regions so information can still travel nationally.
    """

    def __init__(self, cfg: dict):
        self.k = int(cfg["network"]["k"])
        self.rewire_p = float(cfg["network"]["rewire_p"])
        self.cross = float(cfg["network"]["cross_region_share"])
        self.G = nx.Graph()
        self.version = 0

    def build(self, sim) -> None:
        pop, rng = sim.pop, sim.rng
        adults = pop.adults_idx()
        self.G.add_nodes_from(adults.tolist())
        half = max(1, self.k // 2)
        for r in range(len(sim.regions)):
            members = adults[pop.region[adults] == r]
            if len(members) < 2:
                continue
            order = members[np.argsort(pop.age[members] + rng.normal(0, 6, len(members)))]
            m = len(order)
            for a in range(m):
                for step in range(1, min(half, m - 1) + 1):
                    self.G.add_edge(int(order[a]), int(order[(a + step) % m]))
        for u, v in list(self.G.edges()):
            if rng.random() < self.rewire_p:
                w = self._random_target(sim, u, adults)
                if w is not None and not self.G.has_edge(u, w):
                    self.G.remove_edge(u, v)
                    self.G.add_edge(u, w)
        for i in adults:
            p = pop.partner[i]
            if p >= 0 and pop.alive[p] and self.G.has_node(int(p)):
                self.G.add_edge(int(i), int(p))
        self.version += 1

    def _random_target(self, sim, u: int, pool: np.ndarray):
        pop, rng = sim.pop, sim.rng
        if rng.random() < self.cross:
            cand = pool
        else:
            cand = pool[pop.region[pool] == pop.region[u]]
        if len(cand) < 2:
            return None
        for _ in range(5):
            w = int(cand[rng.integers(len(cand))])
            if w != u:
                return w
        return None

    def add_agent(self, sim, i: int, n_links: int | None = None) -> None:
        """Connect a new adult (coming of age, immigrant, or after moving) with homophily."""
        pop, rng = sim.pop, sim.rng
        i = int(i)
        self.G.add_node(i)
        n_links = n_links or self.k
        nodes = np.fromiter(self.G.nodes, dtype=np.int64)
        nodes = nodes[nodes != i]
        if len(nodes) == 0:
            return
        local = nodes[pop.region[nodes] == pop.region[i]]
        n_cross = rng.binomial(n_links, self.cross * self.rewire_p * 2)
        for pool, n in ((local, n_links - n_cross), (nodes, n_cross)):
            if len(pool) == 0 or n <= 0:
                continue
            cand = pool if len(pool) <= 60 else pool[rng.choice(len(pool), 60, replace=False)]
            score = (-np.abs(pop.age[cand] - pop.age[i]) / 12.0
                     - np.abs(pop.issues[cand] - pop.issues[i]).mean(axis=1) * 1.5
                     + rng.gumbel(0, 0.6, len(cand)))
            for j in cand[np.argsort(-score)[:n]]:
                self.G.add_edge(i, int(j))
        for rel in (pop.partner[i], pop.mother[i], pop.father[i]):
            if rel >= 0 and pop.alive[rel] and self.G.has_node(int(rel)):
                self.G.add_edge(i, int(rel))
        self.version += 1

    def remove_agent(self, i: int) -> None:
        if self.G.has_node(int(i)):
            self.G.remove_node(int(i))
            self.version += 1

    def relocate(self, sim, i: int) -> None:
        """After moving region: drop most non-family links and make new local ones."""
        pop, rng = sim.pop, sim.rng
        i = int(i)
        if not self.G.has_node(i):
            return
        family = {int(pop.partner[i]), int(pop.mother[i]), int(pop.father[i])}
        for j in list(self.G.neighbors(i)):
            if j not in family and rng.random() < 0.7:
                self.G.remove_edge(i, j)
        self.add_agent(sim, i, n_links=max(2, self.k // 2))

    def link(self, a: int, b: int) -> None:
        if self.G.has_node(int(a)) and self.G.has_node(int(b)):
            self.G.add_edge(int(a), int(b))
            self.version += 1

    def neighbors(self, i: int) -> list[int]:
        i = int(i)
        return list(self.G.neighbors(i)) if self.G.has_node(i) else []

    def edges(self) -> list[tuple[int, int]]:
        return list(self.G.edges())

    def edge_array(self) -> np.ndarray:
        """Edges as an (m, 2) int array, cached until the network changes."""
        if getattr(self, "_cache_version", None) != self.version or getattr(self, "_cache", None) is None:
            self._cache = np.array(list(self.G.edges()), dtype=np.int64).reshape(-1, 2)
            self._cache_version = self.version
        return self._cache
