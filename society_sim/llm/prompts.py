"""Turn an agent's numeric state into a short, concrete persona for prompts.

Anti-consensus: every prompt carries the agent's own numbers, grievances and an explicit self-interest
line ("a 5-point tax rise would cost YOU 2.1k a year"), so small models argue from interests instead
of drifting into polite agreement.
"""
from __future__ import annotations

import numpy as np

from agents import personas as P
from economy.fiscal import income_tax
from sim.constants import ISSUES, ISSUE_POLES, STATUS_NAMES, EDU_NAMES, EMPLOYED, UNEMPLOYED, RETIRED, STUDENT, TREND_KEYS


def stance(issue: str, x: float) -> str:
    lo, hi = ISSUE_POLES[issue]
    if abs(x) < 0.15:
        return f"undecided on {issue}"
    pole = hi if x > 0 else lo
    strength = "fiercely" if abs(x) > 0.75 else "strongly" if abs(x) > 0.45 else "somewhat"
    return f"{strength} for '{pole.lower()}'"


def stake(sim, i: int, issue: str) -> str:
    pop, econ, pol = sim.pop, sim.econ, sim.policy
    P_ = econ.price_level
    reg = sim.regions[pop.region[i]]
    status = pop.status[i]
    if issue == "taxes":
        gross = pop.income[i] + pop.taxes_paid[i] - pop.benefits[i]
        bumped = dict(pol, income_tax_low=pol["income_tax_low"] + 0.05, income_tax_high=pol["income_tax_high"] + 0.05)
        delta = float(income_tax(np.array([max(gross, 0)]), bumped, econ.avg_wage)[0]
                      - income_tax(np.array([max(gross, 0)]), pol, econ.avg_wage)[0]) / P_
        if pop.benefits[i] > 0.1 * max(pop.income[i], 1):
            return f"Taxes fund the {pop.benefits[i] / P_:.0f}k a year in benefits you receive."
        if delta > 0.2:
            return f"A 5-point income tax rise would cost YOU about {delta:.1f}k a year."
        return "Your income is low enough that tax rises barely touch you."
    if issue == "welfare":
        if pop.benefits[i] > 0:
            return f"You depend on {pop.benefits[i] / P_:.0f}k a year of benefits/pension."
        return f"You pay {pop.taxes_paid[i] / P_:.0f}k a year in tax and get no benefits."
    if issue == "immigration":
        if pop.immigrant[i]:
            return f"You moved here {(sim.month - pop.arrival_month[i]) / 12:.0f} years ago."
        u = econ.region_unemployment[pop.region[i]]
        if pop.education[i] <= 1 and status in (EMPLOYED, UNEMPLOYED):
            return f"In {reg['name']} {u * 100:.0f}% are jobless and you compete for low-skill work."
        return f"{sim.metrics.get('immigrant_share', 0) * 100:.0f}% of residents were born abroad."
    if issue == "environment":
        if status == EMPLOYED and sim.sector_names[pop.sector[i]] in ("agriculture", "manufacturing"):
            return f"Your {sim.sector_names[pop.sector[i]]} job would be squeezed by green rules."
        if pop.age[i] < 35:
            return "You will live with the climate for the next 50 years."
        return f"Environmental quality is {econ.env_quality * 100:.0f}/100."
    if issue == "security":
        c = econ.region_crime[pop.region[i]]
        return f"Crime in {reg['name']} is {'high' if c > 1.15 else 'low' if c < 0.85 else 'average'} (index {c:.2f})."
    if issue == "progress":
        r = pop.religiosity[i]
        return "Faith is central to your life." if r > 0.65 else "You are not religious." if r < 0.25 else "You are mildly religious."
    if issue == "autonomy":
        return f"{reg['name']} {'feels ignored by the capital' if reg['urban'] < 0.5 else 'is a big city that pays for the regions'}."
    return ""


def grievances(sim, i: int) -> list[str]:
    pop, P_ = sim.pop, sim.econ.price_level
    out = []
    if pop.status[i] == UNEMPLOYED:
        out.append(f"unemployed for {pop.unemp_months[i]} months")
    prev = pop.prev_income[i]
    if prev > 0 and pop.income[i] < 0.92 * prev:
        out.append(f"income fell {100 * (1 - pop.income[i] / prev):.0f}% recently")
    if pop.trust[i] < 0.3:
        out.append("deeply distrusts the government")
    if pop.health[i] < 0.45:
        out.append("in poor health")
    if pop.protesting[i] >= 0:
        out.append(f"marching in protests about {ISSUES[pop.protesting[i]]}")
    if pop.wealth[i] < 0:
        out.append(f"in debt ({-pop.wealth[i] / P_:.0f}k)")
    from society import districts
    out += districts.grievance(sim, i)
    return out


def persona(sim, i: int, issue: str) -> str:
    pop, P_ = sim.pop, sim.econ.price_level
    arch = P.ARCHETYPES[pop.archetype[i]]["label"] if pop.archetype[i] >= 0 else "young adult"
    job = STATUS_NAMES[pop.status[i]].lower()
    if pop.status[i] == EMPLOYED:
        job = f"works in {sim.sector_names[pop.sector[i]]}"
    party = sim.politics.parties[pop.party[i]].short if pop.party[i] >= 0 else "no party"
    trends = [TREND_KEYS[t].replace("_", " ") for t in np.flatnonzero(pop.trends[i] > 0)][:2]
    lines = [
        f"{pop.names[i]}, {pop.age[i]:.0f}, {arch}, {job}, {EDU_NAMES[pop.education[i]].lower()} education, lives in {sim.regions[pop.region[i]]['name']}.",
        f"Personality: {P.persona_text(pop, i, arch).split('; ', 1)[1]}. Supports {party}.",
        f"Income {pop.income[i] / P_:.0f}k/yr (richer than {pop.income_pct[i] * 100:.0f}% of people), savings {pop.wealth[i] / P_:.0f}k.",
        f"On {issue}: {stance(issue, pop.issues[i, ISSUES.index(issue)])}. {stake(sim, i, issue)}",
    ]
    from society import districts
    local = districts.describe_for(sim, i)
    if local:
        lines.append(local)
    if getattr(sim, "movements", None) is not None:
        lines += sim.movements.describe_for(sim, i)
    g = grievances(sim, i)
    if g:
        lines.append("Grievances: " + "; ".join(g) + ".")
    if trends:
        lines.append("Into: " + ", ".join(trends) + ".")
    if getattr(sim, "markets", None) is not None:
        from sim.markets import owns_text
        owned = owns_text(sim, i)
        if owned:
            lines.append("Owns: " + owned + ".")
    if pop.memory[i]:
        lines.append("Remembers: " + pop.memory[i][-220:])
    return "\n".join(lines)


def context(sim, issue: str) -> str:
    e, pol = sim.econ, sim.policy
    facts = {
        "taxes": f"Income tax is {pol['income_tax_low'] * 100:.0f}%/{pol['income_tax_high'] * 100:.0f}%, VAT {pol['vat'] * 100:.0f}%.",
        "welfare": f"Unemployment is {e.unemployment * 100:.1f}%; benefits replace {pol['unemployment_benefit'] * 100:.0f}% of wages.",
        "immigration": f"The immigration quota is {pol['immigration_quota']:.1f} per 1000 a year.",
        "environment": f"Environmental quality {e.env_quality * 100:.0f}/100; green spending {pol['spend_environment'] * 100:.1f}% of GDP.",
        "security": f"National crime index {e.crime:.2f}; security spending {pol['spend_security'] * 100:.1f}% of GDP.",
        "progress": f"Religiosity averages {sim.society.indicators.get('religiosity', 0.3) * 100:.0f}%; culture-war debates continue.",
        "autonomy": "Regions argue over power and money versus the capital.",
    }[issue]
    gov = " + ".join(sim.politics.parties[c].short for c in sim.politics.coalition)
    extra = [f"{s.label.lower()} is under way" for s in sim.shocks.active][:2]
    if sim.society.protest:
        extra.append(f"protests {sim.society.protest['label']} fill the streets")
    news = (" Meanwhile " + ", ".join(extra) + ".") if extra else ""
    return (f"{sim.date_str()} in {sim.cfg['country_name']}. Government: {gov}. Growth {e.growth * 100:.1f}%, "
            f"inflation {e.inflation * 100:.1f}%. {facts}{news}")
