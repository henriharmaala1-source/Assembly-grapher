"""Agentic Game Master: turn a plain-language description into simulation effects.

"A cheap electric car launches", "a dam breaks in Lindmoor", "universal basic income is introduced",
"a new religion spreads on social media"... The GM model compiles the text into a validated plan:
temporary modifiers (economy, demography, opinion), sector demand shifts, one-off wealth losses,
policy changes and/or a product or movement that spreads through the social network. Every number
is clamped to a safe range. Without an LLM, a keyword compiler produces a cruder plan.
"""
from __future__ import annotations

import re

import numpy as np

from politics.policy import LEVERS
from sim.constants import ISSUES
from society.trends import FEATURE_ALIASES

CATEGORIES = ["disaster", "economic", "political", "social", "technology", "product", "health", "security",
              "international", "cultural", "other"]
ICONS = {"disaster": "🌪️", "economic": "💹", "political": "🏛️", "social": "🫂", "technology": "🔬", "product": "🛍️",
         "health": "🩺", "security": "🚨", "international": "🌐", "cultural": "🎭", "other": "✨"}


def num(lo, hi):
    return {"type": "number", "minimum": lo, "maximum": hi}


def schema(sim) -> dict:
    issues_obj = lambda lo, hi: {"type": "object", "properties": {i: num(lo, hi) for i in ISSUES}}
    return {
        "type": "object",
        "required": ["headline", "summary", "category", "duration_months", "region", "effects"],
        "properties": {
            "headline": {"type": "string", "maxLength": 110},
            "summary": {"type": "string", "maxLength": 360},
            "category": {"type": "string", "enum": CATEGORIES},
            "duration_months": {"type": "integer", "minimum": 1, "maximum": 120},
            "region": {"type": "string", "enum": ["national"] + [r["name"] for r in sim.regions]},
            "effects": {"type": "object", "properties": {
                "business_confidence": num(-0.6, 0.4), "export_demand": num(-0.6, 0.4),
                "productivity": num(-0.2, 0.2), "inflation": num(-0.05, 0.2), "tech_growth": num(-0.02, 0.06),
                "emergency_spending": num(0, 0.1), "mortality": num(0, 2), "immigration": num(-1, 6),
                "emigration": num(0, 3), "crime": num(-0.5, 1.5), "approval": num(-1, 1),
                "happiness": num(-0.3, 0.3), "wealth_shock": num(-0.6, 0.4),
                "sector_demand": {"type": "object", "properties": {s: num(-0.6, 0.8) for s in sim.sector_names if s != "public"}},
                "issue_salience": issues_obj(0, 3),
                "opinion_push": issues_obj(-0.015, 0.015),
            }},
            "policy_changes": {"type": "object", "properties": {k: num(v["lo"], v["hi"]) for k, v in LEVERS.items()}},
            "spreading": {"type": ["object", "null"], "properties": {
                "name": {"type": "string", "maxLength": 40},
                "emoji": {"type": "string", "maxLength": 4},
                "who_adopts": {"type": "object", "properties": {k: num(-2, 2) for k in FEATURE_ALIASES}},
                "speed": num(0, 1),
                "is_fad": {"type": "boolean"},
                "adopter_effects": {"type": "object", "properties": {
                    "happiness": num(-0.05, 0.05), "health": num(-0.004, 0.004), "online": num(-0.02, 0.03),
                    "spending": num(-0.15, 0.15), "opinion_push": issues_obj(-0.006, 0.006)}},
            }},
        },
    }


SYSTEM = """You are the Game Master of a society simulation of a small European democracy.
Translate the user's described event, product, idea or policy into realistic, PROPORTIONATE numeric effects.
Leave out effects that don't apply (or use 0). Typical magnitudes:
- severe national recession: business_confidence -0.3, export_demand -0.2; mild good news: business_confidence +0.05
- energy price spike: inflation +0.06; deadly pandemic: mortality +0.4; big flood in one region: wealth_shock -0.15
- popular new gadget: sector_demand tech +0.2, plus a 'spreading' product; a scandal: approval -0.5
- effects are temporary over duration_months; wealth_shock is one-off; policy_changes are permanent lever values
- 'spreading' describes something people adopt from friends (product, app, movement, fashion, belief):
  who_adopts weights from -2 to 2 on traits (young, urban, educated, rich, online, religious, green, progressive, ...)
- opinion_push is a small monthly drift on issues (taxes, welfare, immigration, environment, security, progress, autonomy;
  positive = higher taxes / more welfare / more open / greener / tougher on crime / more progressive / more regional autonomy)
Answer with JSON only."""


def gm_prompt(sim, text: str) -> str:
    e, pol = sim.econ, sim.policy
    gov = " + ".join(sim.politics.parties[c].short for c in sim.politics.coalition)
    levers = ", ".join(f"{k}={v:.3g}" for k, v in pol.items())
    return (f"Current state ({sim.date_str()}): population {sim.metrics.get('population')}, growth {e.growth * 100:.1f}%, "
            f"unemployment {e.unemployment * 100:.1f}%, inflation {e.inflation * 100:.1f}%, government {gov}, "
            f"regions: {', '.join(r['name'] for r in sim.regions)}; sectors: {', '.join(sim.sector_names)}.\n"
            f"Policy levers now: {levers}.\n\n"
            f"USER DESCRIBES: {text.strip()}\n\nCompile this into the JSON plan.")


# ------------------------------------------------------------------ keyword fallback
KEYWORDS = [
    (r"\bwar\b|invasion|invade|attack|bomb", dict(category="security", duration_months=36, effects=dict(
        business_confidence=-0.2, export_demand=-0.25, productivity=-0.05, inflation=0.04, emergency_spending=0.06,
        mortality=0.2, emigration=1.5, issue_salience={"security": 2.0}, opinion_push={"security": 0.01}))),
    (r"virus|pandemic|epidemic|disease|outbreak|flu\b|plague", dict(category="health", duration_months=18, effects=dict(
        mortality=0.25, productivity=-0.05, business_confidence=-0.12, emergency_spending=0.02, happiness=-0.1,
        issue_salience={"welfare": 0.8}))),
    (r"crash|collapse|bubble|bank run|bankrupt", dict(category="economic", duration_months=24, effects=dict(
        business_confidence=-0.3, wealth_shock=-0.25, approval=-0.15, issue_salience={"taxes": 0.5, "welfare": 0.5}))),
    (r"inflation|oil|energy|gas price|fuel|price spike", dict(category="economic", duration_months=24, effects=dict(
        inflation=0.07, business_confidence=-0.08, approval=-0.2, issue_salience={"taxes": 0.8}))),
    (r"flood|earthquake|storm|hurricane|wildfire|fire|dam|tsunami|drought", dict(category="disaster", duration_months=12, effects=dict(
        wealth_shock=-0.15, productivity=-0.03, emergency_spending=0.025, mortality=0.05,
        issue_salience={"environment": 1.5}, opinion_push={"environment": 0.006}))),
    (r"refugee|migrant|asylum", dict(category="international", duration_months=18, effects=dict(
        immigration=5.0, emergency_spending=0.006, issue_salience={"immigration": 2.5}))),
    (r"scandal|corrupt|bribe|leak", dict(category="political", duration_months=12, effects=dict(approval=-0.6))),
    (r"\bai\b|artificial intelligence|robot|automation", dict(category="technology", duration_months=60, effects=dict(
        tech_growth=0.02, productivity=0.03, sector_demand={"services": -0.1, "tech": 0.3},
        issue_salience={"welfare": 0.5}))),
    (r"crime|gang|riot|shooting|terror", dict(category="security", duration_months=12, effects=dict(
        crime=0.7, issue_salience={"security": 2.0}, opinion_push={"security": 0.006}))),
    (r"boom|discover|gold|oil field|investment|tourism|harvest|breakthrough", dict(category="economic", duration_months=36, effects=dict(
        business_confidence=0.15, export_demand=0.15, happiness=0.05))),
    (r"peace|prices fall|cheaper energy|ceasefire", dict(category="international", duration_months=24, effects=dict(
        inflation=-0.02, business_confidence=0.08, happiness=0.04))),
    (r"wins|championship|festival|celebrat", dict(category="cultural", duration_months=6, effects=dict(
        happiness=0.08, approval=0.05))),
]
PRODUCT_RE = r"launch|app\b|phone|car\b|product|game|platform|device|gadget|drink|fashion|trend|movement|craze|religion|diet"


def keyword_plan(sim, text: str) -> dict:
    t = text.lower()
    region = next((r["name"] for r in sim.regions if r["name"].lower() in t), "national")
    plan = dict(headline=text.strip()[:110], summary="",
                category="other", duration_months=12, region=region, effects={}, policy_changes={}, spreading=None)
    for pattern, preset in KEYWORDS:
        if re.search(pattern, t):
            plan.update({k: v for k, v in preset.items() if k != "effects"})
            for k, v in preset["effects"].items():
                plan["effects"].setdefault(k, v)
    if re.search(r"tax cut|cut taxes|lower taxes", t):
        plan["policy_changes"].update(income_tax_low=sim.policy["income_tax_low"] - 0.03, income_tax_high=sim.policy["income_tax_high"] - 0.04)
    if re.search(r"raise taxes|tax rise|wealth tax|tax the rich", t):
        plan["policy_changes"].update(income_tax_high=sim.policy["income_tax_high"] + 0.05)
    if re.search(r"basic income|\bubi\b", t):
        plan["policy_changes"].update(unemployment_benefit=0.8, child_benefit=0.08, income_tax_low=sim.policy["income_tax_low"] + 0.04)
    if re.search(PRODUCT_RE, t):
        m = re.search(r"(?:launch(?:es)?|unveils?|releases?|introduces?|opens?)\s+(?:an?\s+|the\s+)?(.{3,40}?)(?:\s+that|\s+which|,|\.|$)", text, re.I)
        name = m.group(1) if m else re.split(r"\s+(?:that|which|goes|is|are)\s+|,", re.sub(r"^(a|an|the)\s+", "", text.strip(), flags=re.I))[0]
        name = name.strip()[:40] or "New craze"
        name = name[0].upper() + name[1:]
        plan["category"] = "product" if plan["category"] == "other" else plan["category"]
        plan["spreading"] = dict(name=name, emoji="✨", who_adopts={"young": 1.0, "online": 0.8, "urban": 0.5},
                                 speed=0.6, is_fad=bool(re.search(r"craze|fad|game|fashion|app", t)),
                                 adopter_effects={"happiness": 0.01})
        plan["effects"].setdefault("sector_demand", {"tech": 0.1})
    if not plan["effects"] and not plan["spreading"] and not plan["policy_changes"]:
        good = len(re.findall(r"good|new|win|success|growth|peace|cure|open", t))
        bad = len(re.findall(r"bad|crisis|fail|loss|close|ban|shortage|strike|death", t))
        plan["effects"] = dict(business_confidence=0.05 * (good - bad), approval=0.05 * (good - bad))
    return plan


# ------------------------------------------------------------------ apply
def apply_plan(sim, plan: dict, source: str, tag: str = "") -> dict:
    eff = plan.get("effects") or {}
    region = plan.get("region", "national")
    r_idx = next((i for i, r in enumerate(sim.regions) if r["name"] == region), -1)
    icon = ICONS.get(plan.get("category", "other"), "✨")
    mods = {}
    pairs = [("business_confidence", "confidence", True), ("export_demand", "foreign_demand", True),
             ("productivity", "productivity", True), ("mortality", "mortality", True),
             ("immigration", "immigration", True), ("emigration", "emigration", True),
             ("inflation", "inflation", False), ("tech_growth", "tech_growth", False),
             ("emergency_spending", "gov_spending", False), ("crime", "crime", False),
             ("approval", "approval", False), ("happiness", "happiness", False)]
    for src, dst, mult in pairs:
        v = float(eff.get(src, 0) or 0)
        if abs(v) > 1e-6:
            mods[dst] = 1 + v if mult else v
    for src, dst in (("sector_demand", "sector_demand"), ("issue_salience", "salience"), ("opinion_push", "opinion_push")):
        d = {k: float(v) for k, v in (eff.get(src) or {}).items() if abs(float(v)) > 1e-6}
        if d:
            mods[dst] = d
    duration = int(plan.get("duration_months", 12))
    profile = "flat" if plan.get("category") in ("product", "technology", "cultural", "social") else "front"
    shock_id = None
    if mods:
        s = sim.shocks.add_custom(sim, plan["headline"][:60], icon, mods, duration, profile, region=r_idx)
        shock_id = s.id
    ws = float(eff.get("wealth_shock", 0) or 0)
    if abs(ws) > 1e-6:
        pop = sim.pop
        idx = pop.alive_idx()
        if r_idx >= 0:
            idx = idx[pop.region[idx] == r_idx]
        pos = idx[pop.wealth[idx] > 0]
        pop.wealth[pos] *= 1 + ws
    applied_policy = []
    changes = {k: v for k, v in (plan.get("policy_changes") or {}).items()
               if k in sim.policy and abs(float(v) - sim.policy[k]) > 0.01 * max(abs(sim.policy[k]), 0.01)}
    if changes:
        applied_policy = sim.politics.set_manual(sim, changes)
    trend_key = None
    spr = plan.get("spreading")
    if spr and spr.get("name"):
        appeal = {"bias": -1.0}
        for k, v in (spr.get("who_adopts") or {}).items():
            if k in FEATURE_ALIASES:
                appeal[FEATURE_ALIASES[k]] = float(v)
        ae = spr.get("adopter_effects") or {}
        spec = dict(label=spr["name"], icon=spr.get("emoji") or "✨", desc=plan.get("summary", ""),
                    rate=0.2 + 0.5 * float(spr.get("speed", 0.5)), decay=0.006,
                    fad=1.0 if spr.get("is_fad") else 0.1, media=0.6, appeal=appeal,
                    happy=float(ae.get("happiness", 0)), push=dict(ae.get("opinion_push") or {}))
        if ae.get("health"):
            spec["health"] = float(ae["health"])
        if ae.get("online"):
            spec["online"] = float(ae["online"])
        if ae.get("spending"):
            spec["spend"] = 1 + float(ae["spending"])
        trend_key = sim.society.start_custom_trend(sim, spec)
    where = f" ({region})" if r_idx >= 0 else ""
    prefix = f"{tag}: " if tag else ""
    summary = plan.get("summary", "") or ""
    tail = f" {summary}" if summary and summary[:40].lower() not in plan["headline"].lower() else ""
    sim.add_event("gm", f"{icon} {prefix}{plan['headline']}{where}.{tail}"[:420])
    return dict(plan=plan, source=source, shock_id=shock_id, trend=trend_key, policy=applied_policy)


async def compile_text(sim, client, text: str) -> tuple[dict, str]:
    """Description -> validated plan, by the GM model or (fallback) keywords."""
    if client is not None and client.available("gm"):
        plan = await client.chat_json("gm", SYSTEM, gm_prompt(sim, text), schema(sim), purpose="describe")
        if plan is not None:
            return plan, "llm"
        client.fallbacks += 1
    return keyword_plan(sim, text), "keywords"


async def describe(sim, client, text: str, preview: bool = False) -> dict:
    """Compile a description with the GM model (fallback: keywords). Apply unless preview."""
    plan, source = await compile_text(sim, client, text)
    plan.setdefault("effects", {})
    plan.setdefault("policy_changes", {})
    plan.setdefault("spreading", None)
    if preview:
        return dict(plan=plan, source=source, applied=False)
    out = apply_plan(sim, plan, source)
    out["applied"] = True
    return out
