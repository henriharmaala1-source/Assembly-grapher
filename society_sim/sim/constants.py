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

TREND_KEYS = ["green_living", "remote_work", "religious_revival", "fitness", "crypto", "conspiracy",
              "labor_movement", "patriotic_revival", "new_platform", "startup_culture", "volunteering",
              "custom1", "custom2", "custom3", "custom4", "custom5", "custom6"]  # custom = products/movements from the Game Master
BUILTIN_TRENDS = 11
N_TRENDS = len(TREND_KEYS)
