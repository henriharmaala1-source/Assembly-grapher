ISSUES = ["taxes", "welfare", "immigration", "environment", "security", "progress", "autonomy"]
K = len(ISSUES)
I_TAX, I_WEL, I_IMM, I_ENV, I_SEC, I_PRO, I_AUT = range(K)

ISSUE_POLES = {
    "taxes": ("Lower taxes", "Higher taxes & redistribution"),
    "welfare": ("Smaller welfare state", "Expand welfare"),
    "immigration": ("Restrict immigration", "Open immigration"),
    "environment": ("Growth first", "Strong environmental protection"),
    "security": ("Civil liberties", "Tough on crime"),
    "progress": ("Tradition", "Progress"),
    "autonomy": ("Central state", "Regional autonomy"),
}

CHILD, STUDENT, EMPLOYED, UNEMPLOYED, RETIRED = range(5)
STATUS_NAMES = ["Child", "Student", "Employed", "Unemployed", "Retired"]
EDU_NAMES = ["Basic", "Secondary", "Vocational", "University"]
BIG5 = ["openness", "conscientiousness", "extraversion", "agreeableness", "neuroticism"]
O, C, E, A, N = range(5)
