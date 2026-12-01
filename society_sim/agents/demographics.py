from __future__ import annotations

import numpy as np

from agents import personas as P
from sim.constants import CHILD, STUDENT, EMPLOYED, UNEMPLOYED, RETIRED, K, I_PRO, I_ENV, I_IMM, O

AGE_BANDS = np.array([5.0, 5.2, 5.4, 5.5, 5.8, 6.2, 6.5, 6.5, 6.3, 6.4, 6.8, 6.9, 6.6, 5.9, 5.0, 3.8, 2.6, 1.5, 0.6, 0.2])
FATE_ALIVE, FATE_DIED, FATE_EMIGRATED = 0, 1, 2


FERTILITY_BASE = 0.33     # peak yearly birth chance for a partnered woman around 30
EMIGRATION_BASE = 0.00011 # monthly emigration chance of a 22-45 year old before adjustments


def _sample_ages(rng, n: int) -> np.ndarray:
    band = rng.choice(len(AGE_BANDS), size=n, p=AGE_BANDS / AGE_BANDS.sum())
    return band * 5 + rng.uniform(0, 5, n)


def _new_adult_traits(sim, arch: int, parents_issues: np.ndarray | None = None) -> dict:
    rng = sim.rng
    big5 = P.sample_big5(rng, arch)
    issues = P.sample_issues(rng, arch, big5)
    if parents_issues is not None:
        # variance-preserving blend: deviations are combined with weights whose squares sum to ~1,
        # so each generation is as diverse as the last instead of regressing to the mean
        mean = np.array(P.ARCHETYPES[arch]["issues"], dtype=float)
        issues = np.clip(mean + 0.5 * (parents_issues - mean) + 0.87 * (issues - mean), -1, 1)
    return dict(big5=big5, issues=issues, core=issues.copy(), salience_base=P.sample_salience(rng, arch), archetype=arch)


def create_initial_population(sim) -> None:
    pop, rng, regions = sim.pop, sim.rng, sim.regions
    n = int(sim.cfg["population"]["initial"])
    shares = np.array([r["pop_share"] for r in regions])
    ages = _sample_ages(rng, n)
    adult_ages = ages[ages >= 18]
    child_ages = ages[ages < 18]
    retire_age = sim.cfg["economy"]["retirement_age"]
    avg_wage = 40.0

    for age in adult_ages:
        r = int(rng.choice(len(regions), p=shares / shares.sum()))
        reg = regions[r]
        sex = int(rng.integers(2))
        arch = P.choose_archetype(rng, age, reg["urban"], allow_student=False)
        traits = _new_adult_traits(sim, arch)
        edu = P.sample_education(rng, arch)
        status, edu_target, sector = EMPLOYED, edu, -1
        if edu >= 2 and age < 18 + (5 if edu == 3 else 2):
            status, edu_target, edu = STUDENT, edu, 1
        elif age >= retire_age:
            status = RETIRED
        elif rng.random() < 0.06:
            status = UNEMPLOYED
        if status in (EMPLOYED, UNEMPLOYED) or status == RETIRED:
            sector = P.sample_sector(rng, arch, reg["mix"], sim.sector_names, edu, sim.min_edu)
        skill = float(rng.lognormal(0, 0.2) * (1 + 0.04 * edu))
        years = max(age - 20, 0)
        wealth = avg_wage * min(years, 45) / 45 * 2.0 * P.ARCHETYPES[arch]["wealth"] * (1 + 0.2 * edu) * rng.lognormal(0, 1.15)
        x, y = P.point_in_region(rng, reg)
        i = pop.add(
            P.random_name(rng, sex), age=age, sex=sex, region=r, education=edu, edu_target=edu_target,
            status=status, sector=sector if status != RETIRED else -1, skill=skill, wealth=wealth,
            health=np.clip(0.95 - 0.005 * max(age - 30, 0) + rng.normal(0, 0.05), 0.2, 1.0),
            trust=np.clip(0.55 + rng.normal(0, 0.15), 0.05, 0.95), loyalty=np.clip(rng.beta(2, 2) + age / 300, 0, 1),
            birth_month=-int(age * 12), x=x, y=y, **traits,
        )
        if status == RETIRED:
            pop.wage[i] = avg_wage * 0.9 * P.ARCHETYPES[arch]["wealth"] ** 0.3 * (1 + 0.15 * edu)
        if status == UNEMPLOYED:
            pop.unemp_months[i] = int(rng.integers(1, 12))

    _pair_initial_couples(sim)
    _attach_children(sim, child_ages)


def _pair_initial_couples(sim) -> None:
    pop, rng = sim.pop, sim.rng
    share = sim.cfg["population"]["partner_share"]
    for r in range(len(sim.regions)):
        idx = np.flatnonzero((pop.view("region") == r) & (pop.view("age") >= 22) & (pop.view("age") <= 85))
        women = [i for i in idx if pop.sex[i] == 1]
        men = [i for i in idx if pop.sex[i] == 0]
        rng.shuffle(women)
        free_men = set(men)
        for w in women:
            if rng.random() > share or not free_men:
                continue
            cand = np.array(list(free_men))
            score = -np.abs(pop.age[cand] - pop.age[w] - 2) / 4 - np.abs(pop.issues[cand] - pop.issues[w]).mean(1) * 2
            score += rng.gumbel(0, 0.5, len(cand))
            m = int(cand[np.argmax(score)])
            if abs(pop.age[m] - pop.age[w]) > 15:
                continue
            pop.partner[w], pop.partner[m] = m, w
            free_men.discard(m)
            pooled = (pop.wealth[w] + pop.wealth[m]) / 2
            pop.wealth[w] = pop.wealth[m] = pooled


def _attach_children(sim, child_ages: np.ndarray) -> None:
    pop, rng = sim.pop, sim.rng
    n = pop.n
    mothers = np.flatnonzero((pop.view("sex") == 1) & (pop.view("age") >= 18))
    for age in child_ages:
        ok = mothers[(pop.age[mothers] - age >= 18) & (pop.age[mothers] - age <= 44)]
        if len(ok) == 0:
            continue
        w = np.where(pop.partner[ok] >= 0, 3.0, 1.0) / (1 + pop.n_children[ok])
        m = int(rng.choice(ok, p=w / w.sum()))
        f = int(pop.partner[m])
        _add_child(sim, m, f, age=age)


def _add_child(sim, mother: int, father: int, age: float = 0.0) -> int:
    pop, rng = sim.pop, sim.rng
    sex = int(rng.integers(2))
    surname = pop.names[father if father >= 0 else mother].split(" ", 1)[1]
    parents = [p for p in (mother, father) if p >= 0]
    issues = pop.issues[parents].mean(axis=0)
    big5 = np.clip(pop.big5[parents].mean(axis=0) * 0.5 + 0.25 + rng.normal(0, 0.12, 5), 0.02, 0.98)
    skill = float(np.exp(0.5 * np.log(pop.skill[parents].mean()) + rng.normal(0, 0.18)))
    imm = bool(pop.immigrant[mother])
    i = pop.add(
        P.random_name(rng, sex, immigrant=imm and rng.random() < 0.5, surname=surname), age=age, sex=sex,
        region=pop.region[mother], mother=mother, father=father, status=CHILD, education=0, skill=skill,
        health=0.95, trust=0.5, birth_month=sim.month - int(age * 12), issues=issues, big5=big5,
        salience_base=np.ones(K), x=pop.x[mother] + rng.normal(0, 0.006), y=pop.y[mother] + rng.normal(0, 0.006),
    )
    for p in parents:
        pop.n_children[p] += 1
    return i


# ---------------------------------------------------------------- monthly step

def step(sim) -> None:
    pop = sim.pop
    alive = pop.alive_idx()
    pop.age[alive] += 1 / 12
    _health(sim, alive)
    _deaths(sim, alive)
    _coming_of_age(sim)
    _education_and_retirement(sim)
    _partnering(sim)
    _births(sim)
    _internal_migration(sim)
    _immigration(sim)
    _emigration(sim)


def _health(sim, idx) -> None:
    pop, rng, econ = sim.pop, sim.rng, sim.econ
    pct = pop.income_pct[idx]
    target = (0.96 - 0.0065 * np.maximum(pop.age[idx] - 30, 0) + 0.06 * (pct - 0.5)
              + 0.12 * (econ.health_quality - 1) + 0.05 * (econ.env_quality - 0.6)
              - 0.05 * (pop.status[idx] == UNEMPLOYED))
    pop.health[idx] += 0.06 * (target - pop.health[idx]) + rng.normal(0, 0.015, len(idx))
    sick = rng.random(len(idx)) < 0.004
    pop.health[idx[sick]] -= rng.uniform(0.1, 0.35, sick.sum())
    pop.health[idx] = np.clip(pop.health[idx], 0.03, 1.0)


def _deaths(sim, idx) -> None:
    pop, rng, econ = sim.pop, sim.rng, sim.econ
    age = pop.age[idx]
    q = 0.000042 * np.exp(0.088 * age) + 0.003 * (age < 1)
    mods = sim.shocks.mods
    q *= (1.6 - pop.health[idx]) * econ.mortality_factor * mods["mortality"]
    q += mods["mortality_old"] * (age >= 65) * (1.5 - pop.health[idx])
    q += mods["mortality_young_men"] * ((age >= 18) & (age <= 45) & (pop.sex[idx] == 0))
    p = 1 - (1 - np.clip(q, 0, 0.95)) ** (1 / 12)
    for i in idx[rng.random(len(idx)) < p]:
        remove_agent(sim, int(i), FATE_DIED)


def remove_agent(sim, i: int, fate: int) -> None:
    pop = sim.pop
    pop.alive[i] = 0
    pop.fate[i] = fate
    partner = pop.partner[i]
    if partner >= 0 and pop.alive[partner]:
        pop.partner[partner] = -1
    if fate == FATE_DIED:
        sim.stats["deaths"] += 1
        estate = pop.wealth[i]
        rate = sim.policy.get("inheritance_tax", 0.0)
        if estate > 0 and not (partner >= 0 and pop.alive[partner]):  # spouses inherit tax-free
            tax = rate * max(estate - 2 * sim.econ.avg_wage, 0)
            estate -= tax
            sim.econ.estate_revenue += tax
            if getattr(sim, "wealth", None) is not None:
                sim.wealth.inheritance_tax_revenue += tax
        if partner >= 0 and pop.alive[partner]:
            pop.wealth[partner] += estate
            if pop.home[i] == 1:
                pop.home[partner] = 1
        else:
            kids = np.flatnonzero(((pop.view("mother") == i) | (pop.view("father") == i)) & (pop.view("alive") == 1))
            if len(kids):
                pop.wealth[kids] += estate / len(kids)
            else:
                sim.econ.estate_revenue += max(estate, 0)
    else:
        sim.stats["emigrants"] += 1
    pop.wealth[i] = 0.0
    sim.net.remove_agent(i)


def _coming_of_age(sim) -> None:
    pop, rng, econ = sim.pop, sim.rng, sim.econ
    n = pop.n
    idx = np.flatnonzero((pop.view("alive") == 1) & (pop.view("status") == CHILD) & (pop.view("age") >= 18))
    years = sim.month / 12
    drift = sim.cfg["opinion"]["cohort_drift"] * years
    for i in idx:
        urban = sim.regions[pop.region[i]]["urban"]
        parents = [p for p in (pop.mother[i], pop.father[i]) if p >= 0]
        parent_edu = max([pop.education[p] for p in parents], default=1)
        p_uni = np.clip(0.22 + 0.15 * (parent_edu == 3) + 0.12 * (econ.edu_quality - 1) * 3 + 0.08 * urban
                        + 0.1 * (pop.skill[i] - 1) + 0.002 * years, 0.05, 0.75)
        p_voc = 0.32
        # Worldview group is chosen from the age-neutral mix, so every generation is as diverse as the
        # first; "student" is a status, not a worldview. Long-run value change comes from cohort_drift.
        arch = P.choose_archetype(rng, 45, urban, allow_student=False)
        ds = getattr(sim, "districts", None)
        p_uni = np.clip(p_uni + 0.4 * (P.ARCHETYPES[arch]["edu"][3] - 0.25)
                        + (ds.edu_bonus(sim, int(i)) if ds is not None else 0.0), 0.03, 0.88)
        roll = rng.random()
        if roll < p_uni:
            pop.status[i], pop.edu_target[i] = STUDENT, 3
        elif roll < p_uni + p_voc:
            pop.status[i], pop.edu_target[i] = STUDENT, 2
        else:
            pop.status[i] = UNEMPLOYED
        pop.education[i] = 1 if rng.random() < 0.8 + 0.1 * (econ.edu_quality - 1) else 0
        t = _new_adult_traits(sim, arch, parents_issues=pop.issues[i])
        t["issues"][I_PRO] = np.clip(t["issues"][I_PRO] + drift + 0.2 * (pop.big5[i, O] - 0.5), -1, 1)
        t["issues"][I_ENV] = np.clip(t["issues"][I_ENV] + drift * 0.7, -1, 1)
        t["issues"][I_IMM] = np.clip(t["issues"][I_IMM] + drift * 0.5, -1, 1)
        pop.issues[i] = t["issues"]
        pop.core[i] = t["issues"]
        pop.salience_base[i] = t["salience_base"]
        pop.archetype[i] = arch
        pop.big5[i] = 0.5 * pop.big5[i] + 0.5 * t["big5"]
        pop.loyalty[i] = 0.2
        pop.trust[i] = np.clip(0.5 + rng.normal(0, 0.12), 0.05, 0.95)
        sim.politics.assign_party(int(i))
        sim.net.add_agent(sim, int(i))
        sim.stats["came_of_age"] += 1


def _education_and_retirement(sim) -> None:
    pop, rng = sim.pop, sim.rng
    n = pop.n
    alive = pop.view("alive") == 1
    status = pop.view("status")
    grads = np.flatnonzero(alive & (status == STUDENT) & (pop.view("age") >= 18 + np.where(pop.view("edu_target") == 3, 5, 2)))
    for i in grads:
        pop.education[i] = pop.edu_target[i]
        pop.status[i] = UNEMPLOYED
        pop.unemp_months[i] = 0
    retire_age = sim.cfg["economy"]["retirement_age"]
    ret = np.flatnonzero(alive & ((status == EMPLOYED) | (status == UNEMPLOYED)) & (pop.view("age") >= retire_age))
    pop.status[ret] = RETIRED
    pop.sector[ret] = -1


def _partnering(sim) -> None:
    pop, rng = sim.pop, sim.rng
    n = pop.n
    alive = pop.view("alive") == 1
    age = pop.view("age")
    single = alive & (pop.view("partner") < 0) & (age >= 20) & (age <= 70)
    seekers = np.flatnonzero(single & (pop.view("sex") == 1))
    seekers = seekers[rng.random(len(seekers)) < 0.018]
    men_all = np.flatnonzero(single & (pop.view("sex") == 0))
    for w in seekers:
        men = men_all[(pop.partner[men_all] < 0) & (np.abs(pop.age[men_all] - pop.age[w]) < 10)]
        if len(men) == 0:
            continue
        same = men[pop.region[men] == pop.region[w]]
        cand = same if len(same) and rng.random() < 0.85 else men
        score = -np.abs(pop.age[cand] - pop.age[w] - 2) / 4 - np.abs(pop.issues[cand] - pop.issues[w]).mean(1) * 2.5
        m = int(cand[np.argmax(score + rng.gumbel(0, 0.5, len(cand)))])
        pop.partner[w], pop.partner[m] = m, int(w)
        if pop.region[m] != pop.region[w]:
            mover, stayer = (w, m) if pop.wage[w] < pop.wage[m] else (m, w)
            move_household(sim, int(mover), int(pop.region[stayer]))
        sim.net.link(int(w), m)
    couples = np.flatnonzero(alive & (pop.view("partner") >= 0) & (pop.view("sex") == 1))
    for w in couples[rng.random(len(couples)) < 0.0015]:
        m = pop.partner[w]
        pop.partner[w] = pop.partner[m] = -1


def _births(sim) -> None:
    pop, rng, pol = sim.pop, sim.rng, sim.policy
    n = pop.n
    age = pop.view("age")
    women = np.flatnonzero((pop.view("alive") == 1) & (pop.view("sex") == 1) & (age >= 18) & (age <= 45)
                           & (pop.view("partner") >= 0))
    if len(women) == 0:
        return
    a = pop.age[women]
    base = FERTILITY_BASE * np.exp(-((a - 30.5) / 6.5) ** 2)
    mod = (1 + 3.0 * (pol["child_benefit"] - 0.05)
           - 0.12 * pop.issues[women, I_PRO]
           + 0.45 * (pop.religiosity[women] - 0.35)
           - 0.08 * (pop.education[women] == 3)
           - 0.2 * (pop.status[women] == UNEMPLOYED)
           - 0.35 * np.maximum(pop.n_children[women] - 1, 0))
    p = np.clip(base * mod, 0, 0.5) / 12
    for w in women[rng.random(len(women)) < p]:
        _add_child(sim, int(w), int(pop.partner[w]))
        sim.stats["births"] += 1


def move_household(sim, i: int, new_region: int) -> None:
    pop, rng = sim.pop, sim.rng
    members = [i]
    kids = np.flatnonzero(((pop.view("mother") == i) | (pop.view("father") == i))
                          & (pop.view("alive") == 1) & (pop.view("status") == CHILD))
    members += kids.tolist()
    for m in members:
        if pop.region[m] == new_region:
            continue
        pop.region[m] = new_region
        pop.x[m], pop.y[m] = P.point_in_region(rng, sim.regions[new_region])
        if pop.status[m] != CHILD:
            sim.net.relocate(sim, m)
    sim.stats["moves"] += 1


def _internal_migration(sim) -> None:
    pop, rng, econ = sim.pop, sim.rng, sim.econ
    n = pop.n
    idx = np.flatnonzero((pop.view("alive") == 1) & (pop.view("status") == UNEMPLOYED) & (pop.view("unemp_months") >= 6))
    movers = idx[rng.random(len(idx)) < 0.025]
    if len(movers) == 0:
        return
    u = econ.region_unemployment
    attract = np.array([r["pop_share"] for r in sim.regions]) * np.clip(1 - u, 0.01, 1) ** 8
    for i in movers:
        a = attract.copy()
        a[pop.region[i]] = 0
        if a.sum() <= 0:
            continue
        dest = int(rng.choice(len(a), p=a / a.sum()))
        if u[dest] < u[pop.region[i]]:
            move_household(sim, int(i), dest)
            p = pop.partner[i]
            if p >= 0 and pop.alive[p]:
                move_household(sim, int(p), dest)


def _immigration(sim) -> None:
    pop, rng = sim.pop, sim.rng
    n_alive = len(pop.alive_idx())
    attract = 1.0 + 3.0 * max(0.08 - sim.econ.unemployment, -0.05)
    lam = sim.policy["immigration_quota"] / 1000 * n_alive / 12 * attract * sim.shocks.mods["immigration"]
    count = rng.poisson(max(lam, 0))
    weights = np.array([r["pop_share"] * (0.3 + r["urban"]) for r in sim.regions])
    for _ in range(count):
        r = int(rng.choice(len(sim.regions), p=weights / weights.sum()))
        reg = sim.regions[r]
        sex = int(rng.integers(2))
        age = float(np.clip(rng.normal(31, 7), 18, 60))
        arch = P.NEWCOMER_ARCH if rng.random() < 0.7 else P.choose_archetype(rng, age, reg["urban"], allow_student=False)
        t = _new_adult_traits(sim, arch)
        edu = P.sample_education(rng, P.NEWCOMER_ARCH)
        x, y = P.point_in_region(rng, reg)
        i = pop.add(
            P.random_name(rng, sex, immigrant=True), age=age, sex=sex, region=r, education=edu, edu_target=edu,
            status=UNEMPLOYED, skill=float(rng.lognormal(0, 0.22) * (1 + 0.04 * edu)), wealth=float(rng.lognormal(1.0, 0.8)),
            health=0.9, trust=0.6, loyalty=0.1, immigrant=1, arrival_month=sim.month,
            birth_month=sim.month - int(age * 12), x=x, y=y, **t,
        )
        sim.politics.assign_party(i)
        sim.net.add_agent(sim, i)
        sim.stats["immigrants"] += 1


def _emigration(sim) -> None:
    pop, rng, econ = sim.pop, sim.rng, sim.econ
    n = pop.n
    age = pop.view("age")
    idx = np.flatnonzero((pop.view("alive") == 1) & (age >= 22) & (age <= 45) & (pop.view("status") != CHILD))
    if len(idx) == 0:
        return
    u_r = econ.region_unemployment[pop.region[idx]]
    p = EMIGRATION_BASE * (1 + 25 * np.maximum(u_r - 0.06, 0) + 8 * max(sim.policy["income_tax_high"] - 0.4, 0)
                   + 2 * (1 - pop.trust[idx]) + 3 * (pop.status[idx] == UNEMPLOYED) + 2 * pop.immigrant[idx])
    p *= sim.shocks.mods["emigration"] * (1 + 3 * max(0.6 - sim.regime.index, 0))
    rich = pop.wealth[idx] > 20 * econ.avg_wage
    p = p + rich * 0.004 * sim.policy.get("wealth_tax", 0.0) * 100
    for i in idx[rng.random(len(idx)) < p]:
        kids = np.flatnonzero(((pop.view("mother") == i) | (pop.view("father") == i))
                              & (pop.view("alive") == 1) & (pop.view("status") == CHILD))
        partner = pop.partner[i]
        remove_agent(sim, int(i), FATE_EMIGRATED)
        if partner >= 0 and pop.alive[partner] and rng.random() < 0.8:
            remove_agent(sim, int(partner), FATE_EMIGRATED)
            for k in kids:
                remove_agent(sim, int(k), FATE_EMIGRATED)
