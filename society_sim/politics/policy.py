from __future__ import annotations

import numpy as np

from sim.constants import I_TAX, I_WEL, I_IMM, I_ENV, I_SEC, I_PRO, I_AUT

LEVERS = {
    "income_tax_low": dict(label="Income tax, low bracket", lo=0.0, hi=0.45, step=0.01, unit="%"),
    "income_tax_high": dict(label="Income tax, high bracket", lo=0.1, hi=0.7, step=0.01, unit="%"),
    "corporate_tax": dict(label="Corporate tax", lo=0.0, hi=0.5, step=0.01, unit="%"),
    "vat": dict(label="VAT", lo=0.0, hi=0.35, step=0.01, unit="%"),
    "unemployment_benefit": dict(label="Unemployment benefit (replacement)", lo=0.1, hi=0.9, step=0.01, unit="%"),
    "pension": dict(label="Pension (replacement)", lo=0.2, hi=0.9, step=0.01, unit="%"),
    "child_benefit": dict(label="Child benefit (share of avg wage)", lo=0.0, hi=0.2, step=0.005, unit="%"),
    "min_wage": dict(label="Minimum wage (share of avg wage)", lo=0.0, hi=0.8, step=0.01, unit="%"),
    "spend_education": dict(label="Education spending (% GDP)", lo=0.02, hi=0.1, step=0.0025, unit="%"),
    "spend_health": dict(label="Health spending (% GDP)", lo=0.03, hi=0.12, step=0.0025, unit="%"),
    "spend_security": dict(label="Security spending (% GDP)", lo=0.005, hi=0.05, step=0.0025, unit="%"),
    "spend_environment": dict(label="Environment spending (% GDP)", lo=0.0, hi=0.04, step=0.0025, unit="%"),
    "spend_infrastructure": dict(label="Infrastructure spending (% GDP)", lo=0.01, hi=0.07, step=0.0025, unit="%"),
    "wealth_tax": dict(label="Wealth tax (annual, above 10x avg wage)", lo=0.0, hi=0.04, step=0.0025, unit="%"),
    "inheritance_tax": dict(label="Inheritance tax (above 2x avg wage)", lo=0.0, hi=0.7, step=0.05, unit="%"),
    "immigration_quota": dict(label="Immigration quota (per 1000 / yr)", lo=0.0, hi=15.0, step=0.5, unit=""),
    "campaign_finance_limits": dict(label="Campaign finance limits (0 none, 100% strict)", lo=0.0, hi=1.0, step=0.05, unit="%"),
    "district_equalisation": dict(label="District funding pooled nationally", lo=0.0, hi=1.0, step=0.05, unit="%"),
}


def clamp(policy: dict) -> dict:
    return {k: float(np.clip(v, LEVERS[k]["lo"], LEVERS[k]["hi"])) for k, v in policy.items()}


def platform_to_policy(x: np.ndarray) -> dict:
    """Translate a position vector (issues in -1..1) into concrete lever targets."""
    t, w, m, e, s, p, a = (x[I_TAX], x[I_WEL], x[I_IMM], x[I_ENV], x[I_SEC], x[I_PRO], x[I_AUT])
    return clamp({
        "income_tax_low": 0.17 + 0.07 * t,
        "income_tax_high": 0.36 + 0.14 * t,
        "corporate_tax": 0.22 + 0.08 * t,
        "vat": 0.20 - 0.03 * t,
        "unemployment_benefit": 0.55 + 0.2 * w,
        "pension": 0.5 + 0.12 * w - 0.03 * p,
        "child_benefit": 0.05 + 0.025 * w - 0.02 * p,
        "min_wage": 0.45 + 0.1 * w,
        "spend_education": 0.055 + 0.01 * p + 0.005 * t,
        "spend_health": 0.07 + 0.01 * w,
        "spend_security": 0.02 + 0.008 * s,
        "spend_environment": 0.01 + 0.012 * e,
        "spend_infrastructure": 0.03 + 0.008 * a,
        "immigration_quota": 4 + 4 * m,
        "wealth_tax": max(0.0, 0.012 * t + 0.004 * w),
        "inheritance_tax": 0.2 + 0.2 * t,
        "campaign_finance_limits": 0.45 + 0.3 * t + 0.1 * w,
        "district_equalisation": 0.4 + 0.25 * w + 0.15 * t,
    })


def describe_change(old: dict, new: dict, threshold: float = 0.1) -> list[str]:
    out = []
    for k, v in new.items():
        o = old[k]
        if abs(v - o) > threshold * max(abs(o), 1e-3):
            meta = LEVERS[k]
            fmt = (lambda z: f"{z * 100:.1f}%") if meta["unit"] == "%" else (lambda z: f"{z:.1f}")
            out.append(f"{meta['label']}: {fmt(o)} → {fmt(v)}")
    return out
