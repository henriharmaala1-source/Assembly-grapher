"""Schema-driven fake LLM for tests and offline demos: returns random but schema-valid JSON."""
import json
import random

import httpx

PHRASES = ["We will fight for working families.", "Lower taxes mean more jobs.", "Our region deserves better.",
           "Safety first, for every street.", "The climate cannot wait.", "I vote for whoever protects my pension."]


def fake(schema: dict, rnd: random.Random):
    t = schema.get("type")
    if isinstance(t, list):
        t = [x for x in t if x != "null"][0]
    if "enum" in schema:
        return rnd.choice(schema["enum"])
    if t == "object":
        props = schema.get("properties", {})
        keys = set(schema.get("required", [])) | set(rnd.sample(list(props), min(3, len(props))))
        return {k: fake(props[k], rnd) for k in keys}
    if t == "array":
        return [fake(schema.get("items", {}), rnd) for _ in range(min(schema.get("maxItems", 3), 3))]
    if t == "number":
        return rnd.uniform(schema.get("minimum", -1), schema.get("maximum", 1))
    if t == "integer":
        return rnd.randint(int(schema.get("minimum", 0)), int(schema.get("maximum", 10)))
    if t == "boolean":
        return rnd.random() < 0.5
    return rnd.choice(PHRASES)[: schema.get("maxLength", 200)]


def transport(seed: int = 0, calls: list | None = None) -> httpx.MockTransport:
    rnd = random.Random(seed)

    def handler(request: httpx.Request):
        if request.url.path.endswith("/health"):
            return httpx.Response(200, json={"status": "ok"})
        body = json.loads(request.content)
        if calls is not None:
            calls.append(body)
        schema = body["response_format"]["json_schema"]["schema"]
        return httpx.Response(200, json={"choices": [{"message": {"content": json.dumps(fake(schema, rnd))}}],
                                         "usage": {"total_tokens": 50}})
    return httpx.MockTransport(handler)
