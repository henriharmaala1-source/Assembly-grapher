from __future__ import annotations

import numpy as np

from sim.constants import ISSUES, K, O, C, A

# Archetypes are lifelong worldview groups. Status (student, retired...) is tracked separately,
# so a retired "industrial worker" keeps the values of that group.
# issues: taxes, welfare, immigration, environment, security, progress, autonomy
ARCHETYPES = [
    dict(key="urban_professional", label="Urban professional", base=1.0, age=(23, 100), age_slope=-0.2, urban=0.8,
         edu=[0.0, 0.1, 0.15, 0.75], sectors={"services": 3, "tech": 2, "public": 1}, wealth=1.5,
         issues=[-0.2, -0.15, 0.45, 0.4, -0.1, 0.55, -0.2], sal={"environment": 0.5, "progress": 0.5},
         big5=[0.70, 0.65, 0.55, 0.50, 0.40]),
    dict(key="entrepreneur", label="Tech entrepreneur", base=0.35, age=(23, 100), age_slope=-0.3, urban=0.9,
         edu=[0.0, 0.1, 0.1, 0.8], sectors={"tech": 5, "services": 1}, wealth=3.0,
         issues=[-0.65, -0.5, 0.4, 0.15, -0.1, 0.5, 0.0], sal={"taxes": 1.5},
         big5=[0.70, 0.60, 0.70, 0.35, 0.30]),
    dict(key="small_business", label="Small-business owner", base=0.85, age=(25, 100), age_slope=0.1, urban=0.0,
         edu=[0.1, 0.4, 0.35, 0.15], sectors={"services": 3, "manufacturing": 1, "agriculture": 1}, wealth=2.0,
         issues=[-0.6, -0.35, -0.2, -0.3, 0.45, -0.2, 0.3], sal={"taxes": 1.2, "security": 0.5},
         big5=[0.45, 0.70, 0.60, 0.40, 0.45]),
    dict(key="industrial_worker", label="Industrial worker", base=1.0, age=(18, 100), age_slope=0.0, urban=-0.1,
         edu=[0.15, 0.45, 0.4, 0.0], sectors={"manufacturing": 5, "services": 1}, wealth=0.7,
         issues=[0.6, 0.65, -0.4, -0.3, 0.3, -0.2, 0.1], sal={"welfare": 1.0, "taxes": 0.5},
         big5=[0.40, 0.55, 0.50, 0.50, 0.50]),
    dict(key="rural_traditionalist", label="Rural traditionalist", base=0.8, age=(18, 100), age_slope=0.3, urban=-0.9,
         edu=[0.25, 0.45, 0.25, 0.05], sectors={"agriculture": 4, "manufacturing": 1, "services": 1}, wealth=1.0,
         issues=[-0.35, -0.15, -0.7, -0.45, 0.55, -0.7, 0.75], sal={"autonomy": 1.0, "progress": 0.8, "immigration": 0.8},
         big5=[0.30, 0.65, 0.45, 0.50, 0.45]),
    dict(key="public_servant", label="Public servant", base=0.8, age=(23, 100), age_slope=0.0, urban=0.3,
         edu=[0.0, 0.15, 0.25, 0.6], sectors={"public": 6}, wealth=1.0,
         issues=[0.5, 0.6, 0.3, 0.4, -0.1, 0.3, -0.2], sal={"welfare": 0.8},
         big5=[0.60, 0.65, 0.50, 0.65, 0.45]),
    dict(key="green_idealist", label="Green idealist", base=0.5, age=(18, 100), age_slope=-0.6, urban=0.7,
         edu=[0.0, 0.2, 0.2, 0.6], sectors={"services": 2, "public": 1, "tech": 1}, wealth=0.8,
         issues=[0.5, 0.5, 0.7, 0.9, -0.5, 0.8, 0.2], sal={"environment": 1.8},
         big5=[0.85, 0.50, 0.55, 0.65, 0.55]),
    dict(key="service_worker", label="Precarious service worker", base=1.0, age=(18, 100), age_slope=-0.2, urban=0.4,
         edu=[0.25, 0.55, 0.2, 0.0], sectors={"services": 5}, wealth=0.4,
         issues=[0.3, 0.5, -0.3, -0.1, 0.35, -0.1, 0.0], sal={"welfare": 1.2},
         big5=[0.45, 0.45, 0.55, 0.50, 0.60]),
    dict(key="religious_conservative", label="Religious conservative", base=0.6, age=(18, 100), age_slope=0.5, urban=-0.4,
         edu=[0.15, 0.45, 0.25, 0.15], sectors={"services": 1, "agriculture": 1, "manufacturing": 1, "public": 1}, wealth=1.0,
         issues=[-0.25, 0.0, -0.4, 0.1, 0.55, -0.85, 0.2], sal={"progress": 1.5},
         big5=[0.30, 0.70, 0.50, 0.65, 0.40]),
    dict(key="student", label="Student", base=0.0, age=(18, 25), age_slope=0.0, urban=0.6,
         edu=[0.0, 1.0, 0.0, 0.0], sectors={}, wealth=0.2,
         issues=[0.3, 0.3, 0.55, 0.65, -0.35, 0.65, 0.0], sal={"environment": 0.6, "progress": 0.6},
         big5=[0.70, 0.45, 0.60, 0.55, 0.50]),
    dict(key="newcomer", label="Immigrant worker", base=0.0, age=(18, 100), age_slope=0.0, urban=0.5,
         edu=[0.2, 0.35, 0.2, 0.25], sectors={"services": 3, "manufacturing": 2, "agriculture": 1, "tech": 1}, wealth=0.3,
         issues=[0.2, 0.45, 0.85, 0.1, 0.0, -0.1, -0.3], sal={"immigration": 1.5, "welfare": 0.5},
         big5=[0.55, 0.60, 0.50, 0.55, 0.50]),
]
ARCH_INDEX = {a["key"]: i for i, a in enumerate(ARCHETYPES)}
STUDENT_ARCH = ARCH_INDEX["student"]
NEWCOMER_ARCH = ARCH_INDEX["newcomer"]

FIRST_M = ["Aron", "Bertil", "Casimir", "Dag", "Elias", "Felix", "Gustav", "Henrik", "Ivo", "Jonas", "Kai", "Leon",
           "Matti", "Nils", "Oskar", "Paavo", "Rasmus", "Sten", "Tobias", "Urho", "Viktor", "Walter", "Anton", "Emil",
           "Joel", "Lauri", "Mikael", "Otto", "Sami", "Teo", "Vilho", "Arvid", "Halvar", "Erik", "Leo", "Jarl"]
FIRST_F = ["Aino", "Brita", "Cecilia", "Dagny", "Elin", "Freja", "Greta", "Hanna", "Ida", "Juni", "Kaisa", "Liv",
           "Maja", "Nora", "Olga", "Petra", "Ronja", "Saga", "Tilda", "Ulla", "Vera", "Wilma", "Alma", "Ellen",
           "Iris", "Linnea", "Selma", "Stina", "Tuva", "Ylva", "Astrid", "Signe", "Edda", "Mira", "Lotta", "Senja"]
FIRST_IMM = ["Amir", "Leila", "Tariq", "Nadia", "Kofi", "Ama", "Rahul", "Priya", "Mateo", "Lucia", "Yusuf", "Zainab",
             "Dmitri", "Oksana", "Chen", "Mei", "Omar", "Fatima", "Tomas", "Ana", "Kwame", "Esi", "Arjun", "Sana"]
SURNAMES = ["Aalto", "Berg", "Dahl", "Ek", "Falk", "Grahn", "Holm", "Isaksen", "Juhl", "Kallio", "Lind", "Moberg",
            "Nyström", "Ojala", "Pihl", "Quist", "Rask", "Sund", "Tervo", "Ulfsson", "Vik", "Wahl", "Ylinen", "Åström",
            "Brandt", "Carlsen", "Engström", "Forsman", "Heikkilä", "Krogh", "Lehto", "Mäkelä", "Norberg", "Sjöberg"]
SURNAMES_IMM = ["Haddad", "Mensah", "Sharma", "García", "Rahimi", "Okafor", "Novak", "Wang", "Kovalenko", "Silva",
                "Hussein", "Nguyen", "Popescu", "Demir", "Banda", "Reyes"]


def random_name(rng: np.random.Generator, sex: int, immigrant: bool = False, surname: str | None = None) -> str:
    if immigrant:
        first = FIRST_IMM[rng.integers(len(FIRST_IMM))]
        last = surname or SURNAMES_IMM[rng.integers(len(SURNAMES_IMM))]
    else:
        pool = FIRST_F if sex == 1 else FIRST_M
        first = pool[rng.integers(len(pool))]
        last = surname or SURNAMES[rng.integers(len(SURNAMES))]
    return f"{first} {last}"


def archetype_weights(age: float, urban: float, allow_student: bool = True) -> np.ndarray:
    w = np.zeros(len(ARCHETYPES))
    for i, a in enumerate(ARCHETYPES):
        lo, hi = a["age"]
        if a["base"] <= 0 or age < lo or age > hi:
            continue
        if a["key"] == "student" and not allow_student:
            continue
        urb = a["urban"]
        loc = (0.25 + urban) ** urb if urb >= 0 else (1.25 - urban) ** (-urb)
        w[i] = a["base"] * loc * np.exp(a["age_slope"] * (age - 45) / 20)
    return w / w.sum()


def choose_archetype(rng, age: float, urban: float, allow_student: bool = True) -> int:
    return int(rng.choice(len(ARCHETYPES), p=archetype_weights(age, urban, allow_student)))


def sample_big5(rng, arch: int) -> np.ndarray:
    return np.clip(np.array(ARCHETYPES[arch]["big5"]) + rng.normal(0, 0.15, 5), 0.02, 0.98)


def sample_issues(rng, arch: int, big5: np.ndarray, noise: float = 0.28) -> np.ndarray:
    x = np.array(ARCHETYPES[arch]["issues"], dtype=float) + rng.normal(0, noise, K)
    x[ISSUES.index("progress")] += 0.4 * (big5[O] - 0.5)
    x[ISSUES.index("immigration")] += 0.3 * (big5[O] - 0.5)
    x[ISSUES.index("security")] += 0.3 * (big5[C] - 0.5)
    x[ISSUES.index("welfare")] += 0.2 * (big5[A] - 0.5)
    return np.clip(x, -1, 1)


def sample_salience(rng, arch: int) -> np.ndarray:
    s = np.ones(K)
    for issue, bonus in ARCHETYPES[arch]["sal"].items():
        s[ISSUES.index(issue)] += bonus
    s *= rng.gamma(4.0, 0.25, K)
    return s / s.mean()


def sample_education(rng, arch: int) -> int:
    return int(rng.choice(4, p=ARCHETYPES[arch]["edu"]))


def sample_sector(rng, arch: int, region_mix: dict, sector_names: list[str], education: int, min_edu: dict) -> int:
    prefs = ARCHETYPES[arch]["sectors"] or {"services": 1}
    w = np.array([
        (prefs.get(s, 0.15)) * region_mix.get(s, 0.01) * (1.0 if education >= min_edu[s] else 0.0)
        for s in sector_names
    ], dtype=float)
    if w.sum() <= 0:
        w = np.array([region_mix.get(s, 0.01) * (education >= min_edu[s]) for s in sector_names], dtype=float)
    return int(rng.choice(len(sector_names), p=w / w.sum()))


def point_in_region(rng, region: dict) -> tuple[float, float]:
    ang = rng.uniform(0, 2 * np.pi)
    rad = region["r"] * np.sqrt(rng.uniform(0, 1)) ** (1.3 if region["urban"] > 0.6 else 0.9)
    return region["x"] + rad * np.cos(ang) * 1.0, region["y"] + rad * np.sin(ang) * 1.35


def persona_text(pop, i: int, archetype_label: str) -> str:
    """Compact persona description; reused later as the LLM persona prompt."""
    from sim.constants import BIG5
    traits = []
    for k, name in enumerate(BIG5):
        v = pop.big5[i, k]
        if v > 0.68:
            traits.append(f"high {name}")
        elif v < 0.32:
            traits.append(f"low {name}")
    return f"{archetype_label}; " + (", ".join(traits) if traits else "balanced temperament")
