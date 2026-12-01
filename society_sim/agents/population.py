from __future__ import annotations

import numpy as np

from sim.constants import K, N_TRENDS

# Column store: one numpy array per field, row index == agent id (ids are never reused,
# dead agents keep their row with alive=False). This keeps 2000+ agents fast to update.
FLOAT_COLS = {
    "age": 0.0, "wealth": 0.0, "wage": 0.0, "income": 0.0, "prev_income": 0.0,
    "consumption": 0.0, "health": 0.8, "skill": 1.0, "loyalty": 0.5, "trust": 0.5,
    "satisfaction": 0.5, "x": 0.5, "y": 0.5, "income_pct": 0.5, "benefits": 0.0, "taxes_paid": 0.0,
    "religiosity": 0.4, "online": 0.4, "civic": 0.3, "happiness": 0.6, "grievance": 0.0, "spend_mult": 1.0,
}
INT_COLS = {
    "alive": 1, "sex": 0, "region": 0, "archetype": -1, "partner": -1, "mother": -1, "father": -1,
    "n_children": 0, "education": 0, "edu_target": 1, "status": 0, "sector": -1, "party": -1,
    "unemp_months": 0, "birth_month": 0, "immigrant": 0, "arrival_month": 0, "last_vote": -1,
    "conversations": 0, "fate": 0, "protesting": -1, "outlet": -1, "home": 0, "district": -1, "faith": -1, "movement": -1, "suffering": 0,
}
MATRIX_COLS = {"big5": 5, "issues": K, "core": K, "salience_base": K, "salience": K, "anchor": K, "anchor_w": K, "trends": N_TRENDS}


class Population:
    def __init__(self, capacity: int = 256):
        self.n = 0
        self.capacity = capacity
        for name, default in FLOAT_COLS.items():
            setattr(self, name, np.full(capacity, default, dtype=np.float64))
        for name, default in INT_COLS.items():
            setattr(self, name, np.full(capacity, default, dtype=np.int64))
        for name, width in MATRIX_COLS.items():
            setattr(self, name, np.zeros((capacity, width), dtype=np.float64))
        self.names: list[str] = []
        self.memory: list[str] = []

    def _grow(self, needed: int) -> None:
        new_cap = max(self.capacity * 2, needed)
        for name, default in FLOAT_COLS.items():
            arr = getattr(self, name)
            setattr(self, name, np.concatenate([arr, np.full(new_cap - self.capacity, default, dtype=arr.dtype)]))
        for name, default in INT_COLS.items():
            arr = getattr(self, name)
            setattr(self, name, np.concatenate([arr, np.full(new_cap - self.capacity, default, dtype=arr.dtype)]))
        for name, width in MATRIX_COLS.items():
            arr = getattr(self, name)
            setattr(self, name, np.concatenate([arr, np.zeros((new_cap - self.capacity, width))]))
        self.capacity = new_cap

    def add(self, name: str, **fields) -> int:
        if self.n >= self.capacity:
            self._grow(self.n + 1)
        i = self.n
        self.n += 1
        for key, val in fields.items():
            getattr(self, key)[i] = val
        self.names.append(name)
        self.memory.append("")
        return i

    def upgrade(self) -> None:
        """Add columns introduced after a save was written."""
        for name, default in list(FLOAT_COLS.items()) + list(INT_COLS.items()):
            if not hasattr(self, name):
                dtype = np.float64 if name in FLOAT_COLS else np.int64
                setattr(self, name, np.full(self.capacity, default, dtype=dtype))
        for name, width in MATRIX_COLS.items():
            if not hasattr(self, name) or getattr(self, name).shape[1] != width:
                old = getattr(self, name, None)
                new = np.zeros((self.capacity, width))
                if old is not None:
                    new[:, : min(width, old.shape[1])] = old[:, : min(width, old.shape[1])]
                setattr(self, name, new)

    def alive_idx(self) -> np.ndarray:
        return np.flatnonzero(self.alive[: self.n] == 1)

    def adults_idx(self, min_age: float = 18.0) -> np.ndarray:
        n = self.n
        return np.flatnonzero((self.alive[:n] == 1) & (self.age[:n] >= min_age))

    def view(self, col: str) -> np.ndarray:
        return getattr(self, col)[: self.n]
