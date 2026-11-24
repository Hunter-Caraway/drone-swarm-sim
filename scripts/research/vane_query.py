#!/usr/bin/env python3
"""Query the local Vane research engine and print (or save) a source-cited answer.

Usage:
  scripts/research/vane_query.py "question"                 # print answer + sources
  scripts/research/vane_query.py "question" --save docs/research/R2-topic.md
  scripts/research/vane_query.py "question" --mode quality --sources web academic

Vane runs locally at http://127.0.0.1:3001 (override with VANE_URL), backed by
Ollama. Vane output is a lead, not ground truth: check the cited URLs before
treating a claim as verified.
"""
import argparse
import datetime as dt
import json
import os
import sys
import urllib.request

VANE_URL = os.environ.get("VANE_URL", "http://127.0.0.1:3001")
CHAT_PROVIDER = os.environ.get("VANE_CHAT_PROVIDER", "Ollama (local)")
CHAT_MODEL = os.environ.get("VANE_CHAT_MODEL", "gpt-oss:20b")
EMBED_PROVIDER = os.environ.get("VANE_EMBED_PROVIDER", "Transformers")
EMBED_MODEL = os.environ.get("VANE_EMBED_MODEL", "Xenova/all-MiniLM-L6-v2")


TIMEOUT_S = int(os.environ.get("VANE_TIMEOUT_S", "240"))


def _request(path, body=None, timeout=30):
    data = json.dumps(body).encode() if body is not None else None
    req = urllib.request.Request(
        VANE_URL + path, data=data, headers={"Content-Type": "application/json"}
    )
    with urllib.request.urlopen(req, timeout=timeout) as resp:
        return json.load(resp)


def provider_ids():
    providers = _request("/api/providers")["providers"]
    by_name = {p["name"]: p["id"] for p in providers}
    try:
        return by_name[CHAT_PROVIDER], by_name[EMBED_PROVIDER]
    except KeyError as exc:
        sys.exit(f"Vane provider {exc} not configured; have: {sorted(by_name)}")


def query(question, mode, sources):
    chat_id, embed_id = provider_ids()
    body = {
        "query": question,
        "sources": sources,
        "optimizationMode": mode,
        "chatModel": {"providerId": chat_id, "key": CHAT_MODEL},
        "embeddingModel": {"providerId": embed_id, "key": EMBED_MODEL},
    }
    # gpt-oss occasionally emits a malformed tool call and Vane never responds,
    # so use a bounded timeout and retry once before giving up.
    for attempt in (1, 2):
        try:
            result = _request("/api/search", body, timeout=TIMEOUT_S)
            break
        except TimeoutError:
            if attempt == 2:
                raise
            print(f"Vane timed out after {TIMEOUT_S}s; retrying once...", file=sys.stderr)
    refs = []
    for src in result.get("sources", []):
        meta = src.get("metadata", {})
        url = meta.get("url")
        if url and url not in [r[1] for r in refs]:
            refs.append((meta.get("title", url), url))
    return result.get("message", ""), refs


def to_markdown(question, answer, refs, mode):
    today = dt.date.today().isoformat()
    rows = "\n".join(
        f"| V{i} | {t.replace('|', '/')} | {u} |" for i, (t, u) in enumerate(refs, 1)
    )
    return f"""# Vane research: {question}

- **Origin:** local Vane ({CHAT_MODEL} via {CHAT_PROVIDER}), mode `{mode}`, {today}.
- **Status:** Unverified machine summary. Claims are "source-cited", not confirmed; check the URLs below before relying on them.
- **Use:** research input only. Project-owner requirements override it. Simulation results are never real-world flight validation.

## Sources
| ID | Title | URL |
|---|---|---|
{rows or '| - | (no sources returned) | - |'}

## Answer (verbatim from Vane)
{answer}
"""


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("question")
    ap.add_argument("--mode", default="balanced", choices=["speed", "balanced", "quality"])
    ap.add_argument("--sources", nargs="+", default=["web"], help="e.g. web academic discussions")
    ap.add_argument("--save", metavar="PATH", help="write a Markdown research note")
    ap.add_argument("--json", action="store_true", help="print raw JSON")
    args = ap.parse_args()

    try:
        answer, refs = query(args.question, args.mode, args.sources)
    except OSError as exc:
        sys.exit(
            f"Vane query failed ({exc}). Treat the fact as UNVERIFIED / [OPEN]. "
            f"Check `docker ps` for the `vane` container, or rephrase the question."
        )

    if args.json:
        print(json.dumps({"answer": answer, "sources": refs}, indent=2))
    else:
        print(answer)
        print("\nSources:" if refs else "\nSources: none returned (treat answer as unsupported)")
        for i, (title, url) in enumerate(refs, 1):
            print(f"  [V{i}] {title} - {url}")
    if args.save:
        with open(args.save, "w", encoding="utf-8") as fh:
            fh.write(to_markdown(args.question, answer, refs, args.mode))
        print(f"\nSaved {args.save}", file=sys.stderr)


if __name__ == "__main__":
    main()
