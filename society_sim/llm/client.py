"""Async client for local OpenAI-compatible LLM servers (llama-server, Ollama, LM Studio).

Features: per-role concurrency (matches the server's parallel slots), JSON-schema constrained output,
validation + one retry, prompt cache, JSONL call log, health tracking with a circuit breaker so an
unreachable server never slows the numeric simulation down.
"""
from __future__ import annotations

import asyncio
import hashlib
import json
import re
import time
from collections import OrderedDict
from pathlib import Path

import httpx

THINK_RE = re.compile(r"<think>.*?</think>", re.S)


# ------------------------------------------------------------------ minimal JSON-schema validation
def validate(obj, schema: dict, path: str = "$") -> list[str]:
    errs: list[str] = []
    t = schema.get("type")
    if "enum" in schema and obj not in schema["enum"]:
        return [f"{path}: {obj!r} not in enum"]
    if t == "object":
        if not isinstance(obj, dict):
            return [f"{path}: expected object"]
        for k in schema.get("required", []):
            if k not in obj:
                errs.append(f"{path}.{k}: missing")
        props = schema.get("properties", {})
        for k, v in obj.items():
            if k in props:
                errs += validate(v, props[k], f"{path}.{k}")
            elif isinstance(schema.get("additionalProperties"), dict):
                errs += validate(v, schema["additionalProperties"], f"{path}.{k}")
    elif t == "array":
        if not isinstance(obj, list):
            return [f"{path}: expected array"]
        for i, v in enumerate(obj[: schema.get("maxItems", 1000)]):
            errs += validate(v, schema.get("items", {}), f"{path}[{i}]")
    elif t == "string":
        if not isinstance(obj, str):
            return [f"{path}: expected string"]
    elif t in ("number", "integer"):
        if isinstance(obj, bool) or not isinstance(obj, (int, float)):
            return [f"{path}: expected number"]
    elif t == "boolean" and not isinstance(obj, bool):
        return [f"{path}: expected boolean"]
    elif isinstance(t, list):
        if obj is None and "null" in t:
            return []
        return validate(obj, {**schema, "type": [x for x in t if x != "null"][0]}, path)
    return errs


def clamp_to_schema(obj, schema: dict):
    """Clip numbers to minimum/maximum and truncate strings to maxLength (small models overshoot)."""
    t = schema.get("type")
    if isinstance(t, list) and obj is not None:
        t = [x for x in t if x != "null"][0]
    if t == "object" and isinstance(obj, dict):
        props = schema.get("properties", {})
        extra = schema.get("additionalProperties")
        out = {}
        for k, v in obj.items():
            if k in props:
                out[k] = clamp_to_schema(v, props[k])
            elif isinstance(extra, dict):
                out[k] = clamp_to_schema(v, extra)
        return out
    if t == "array" and isinstance(obj, list):
        return [clamp_to_schema(v, schema.get("items", {})) for v in obj[: schema.get("maxItems", 1000)]]
    if t in ("number", "integer") and isinstance(obj, (int, float)) and not isinstance(obj, bool):
        lo, hi = schema.get("minimum", -1e18), schema.get("maximum", 1e18)
        v = min(max(obj, lo), hi)
        return int(round(v)) if t == "integer" else float(v)
    if t == "string" and isinstance(obj, str) and "maxLength" in schema:
        return obj[: schema["maxLength"]]
    return obj


def extract_json(text: str):
    text = THINK_RE.sub("", text or "").strip()
    if text.startswith("```"):
        text = text.strip("`")
        text = text[text.find("{"):] if "{" in text else text
    try:
        return json.loads(text)
    except json.JSONDecodeError:
        start, end = text.find("{"), text.rfind("}")
        if start >= 0 and end > start:
            return json.loads(text[start:end + 1])
        raise


class RoleStatus:
    def __init__(self, name: str, base_url: str):
        self.name, self.base_url = name, base_url
        self.state = "unknown"          # unknown | loading | ok | unreachable | error
        self.message = ""
        self.down_until = 0.0
        self.calls = self.ok = self.failures = self.cached = self.retries = 0
        self.latency_ms = 0.0
        self.tokens = 0

    def to_dict(self) -> dict:
        return dict(name=self.name, url=self.base_url, state=self.state, message=self.message, calls=self.calls,
                    ok=self.ok, failures=self.failures, cached=self.cached, retries=self.retries,
                    latency_ms=round(self.latency_ms), tokens=self.tokens)


class LLMClient:
    def __init__(self, cfg: dict, log_path: Path | None = None, transport: httpx.AsyncBaseTransport | None = None):
        self.cfg = cfg
        lc = cfg.get("llm", {})
        self.enabled = bool(lc.get("enabled", False))
        self.json_mode = lc.get("json_mode", "json_schema")
        self.no_think = bool(lc.get("disable_thinking", True))
        self.timeout = float(lc.get("timeout_s", 90))
        self.roles = {r: lc.get(r, {}) for r in ("citizen", "gm")}
        self.status = {r: RoleStatus(r, self.roles[r].get("base_url", "")) for r in self.roles}
        self.sems = {r: asyncio.Semaphore(max(1, int(self.roles[r].get("parallel", 4)))) for r in self.roles}
        self.cache: OrderedDict = OrderedDict()
        self.cache_size = int(lc.get("cache_size", 5000))
        self.log_path = log_path if lc.get("log_calls", True) else None
        self.transport = transport
        self._http: httpx.AsyncClient | None = None
        self.fallbacks = 0

    @property
    def http(self) -> httpx.AsyncClient:
        if self._http is None:
            # trust_env=False: never route local calls through a system proxy
            self._http = httpx.AsyncClient(timeout=self.timeout, transport=self.transport, trust_env=False)
        return self._http

    async def close(self) -> None:
        if self._http is not None:
            await self._http.aclose()
            self._http = None

    def available(self, role: str) -> bool:
        st = self.status[role]
        return self.enabled and time.monotonic() >= st.down_until

    async def health(self, role: str) -> str:
        st = self.status[role]
        base = st.base_url.rstrip("/")
        root = base[:-3] if base.endswith("/v1") else base
        try:
            r = await self.http.get(root + "/health", timeout=3)
            if r.status_code == 503:
                st.state, st.message = "loading", "model is loading"
            elif r.status_code < 400:
                st.state, st.message, st.down_until = "ok", "", 0.0
            else:
                r2 = await self.http.get(base + "/models", timeout=3)
                st.state = "ok" if r2.status_code < 400 else "error"
                st.message = "" if st.state == "ok" else f"HTTP {r2.status_code}"
        except httpx.HTTPError as exc:
            st.state, st.message = "unreachable", f"cannot reach {base} ({type(exc).__name__})"
        return st.state

    def _log(self, rec: dict) -> None:
        if not self.log_path:
            return
        try:
            self.log_path.parent.mkdir(parents=True, exist_ok=True)
            if self.log_path.exists() and self.log_path.stat().st_size > 50_000_000:
                self.log_path.replace(self.log_path.with_suffix(".old.jsonl"))
            with self.log_path.open("a", encoding="utf-8") as f:
                f.write(json.dumps(rec, ensure_ascii=False) + "\n")
        except OSError:
            pass

    async def chat_json(self, role: str, system: str, user: str, schema: dict, purpose: str = "",
                        max_tokens: int | None = None, temperature: float | None = None) -> dict | None:
        """Return validated JSON or None (caller must then use its rule-based fallback)."""
        if not self.available(role):
            return None
        rc = self.roles[role]
        st = self.status[role]
        max_tokens = max_tokens or int(rc.get("max_tokens", 256))
        temperature = float(rc.get("temperature", 0.7) if temperature is None else temperature)
        if self.no_think:
            user = user + "\n/no_think"
        key = hashlib.sha1(json.dumps([role, system, user, schema, temperature], sort_keys=True).encode()).hexdigest()
        if key in self.cache:
            self.cache.move_to_end(key)
            st.cached += 1
            return self.cache[key]
        messages = [{"role": "system", "content": system}, {"role": "user", "content": user}]
        for attempt in range(2):
            result, raw, err = await self._call(role, messages, schema, max_tokens, temperature if attempt == 0 else 0.2)
            rec = dict(ts=time.time(), role=role, purpose=purpose, attempt=attempt, messages=messages,
                       raw=raw, ok=result is not None, error=err)
            self._log(rec)
            if result is not None:
                self.cache[key] = result
                if len(self.cache) > self.cache_size:
                    self.cache.popitem(last=False)
                return result
            if err and err.startswith("unreachable"):
                break
            st.retries += 1
            messages = messages + [{"role": "assistant", "content": raw or ""},
                                   {"role": "user", "content": "That was not valid. Reply with ONLY the JSON object matching the schema."}]
        return None

    async def _call(self, role, messages, schema, max_tokens, temperature):
        rc, st = self.roles[role], self.status[role]
        body = {"model": rc.get("model", "local"), "messages": messages, "max_tokens": max_tokens,
                "temperature": temperature}
        if self.json_mode == "json_schema":
            body["response_format"] = {"type": "json_schema", "json_schema": {"name": "reply", "schema": schema, "strict": True}}
        elif self.json_mode == "json_object":
            body["response_format"] = {"type": "json_object"}
        if self.no_think:
            body["chat_template_kwargs"] = {"enable_thinking": False}
        st.calls += 1
        t0 = time.perf_counter()
        async with self.sems[role]:
            try:
                r = await self.http.post(st.base_url.rstrip("/") + "/chat/completions", json=body)
            except httpx.HTTPError as exc:
                st.failures += 1
                st.state, st.message = "unreachable", f"cannot reach {st.base_url} ({type(exc).__name__})"
                st.down_until = time.monotonic() + 20
                return None, None, f"unreachable: {exc!r}"
        st.latency_ms = 0.8 * st.latency_ms + 0.2 * (time.perf_counter() - t0) * 1000 if st.latency_ms else (time.perf_counter() - t0) * 1000
        if r.status_code == 503:
            st.state, st.message, st.down_until = "loading", "model is loading", time.monotonic() + 5
            st.failures += 1
            return None, None, "unreachable: loading"
        if r.status_code >= 400:
            st.failures += 1
            st.state, st.message = "error", f"HTTP {r.status_code}: {r.text[:160]}"
            return None, r.text[:500], f"http {r.status_code}"
        st.state, st.message = "ok", ""
        try:
            data = r.json()
            raw = data["choices"][0]["message"]["content"]
            st.tokens += int(data.get("usage", {}).get("total_tokens", 0))
        except (ValueError, KeyError, IndexError, TypeError):
            st.failures += 1
            return None, r.text[:500], "bad response shape"
        try:
            obj = extract_json(raw)
        except (json.JSONDecodeError, ValueError):
            st.failures += 1
            return None, raw, "invalid json"
        obj = clamp_to_schema(obj, schema)
        errs = validate(obj, schema)
        if errs:
            st.failures += 1
            return None, raw, "; ".join(errs[:4])
        st.ok += 1
        return obj, raw, None

    def snapshot(self) -> dict:
        return dict(enabled=self.enabled, roles={r: s.to_dict() for r, s in self.status.items()},
                    fallbacks=self.fallbacks, cache=len(self.cache))
