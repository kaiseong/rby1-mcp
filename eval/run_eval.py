"""Run evaluation QA pairs through Claude Code headless (`claude -p`) with only this MCP server.

Each question runs in its own session with built-in tools disabled, so the agent can only use
the rby1 tools. Grading is lenient: the reply must contain every expected substring
(case-insensitive). Records accuracy, tool calls, tool errors, duration and tokens.

Usage: python eval/run_eval.py eval/evaluation_1.80.xml eval/mcp.180.json [--model NAME]
"""

import argparse
import json
import pathlib
import subprocess
import time
import xml.etree.ElementTree as ET

SUFFIX = " Use the rby1 tools. Reply with only the final answer, no explanation."


def run_one(question, mcp_config, model):
    cmd = ["claude", "-p", question + SUFFIX, "--mcp-config", mcp_config, "--strict-mcp-config",
           "--tools", "", "--allowedTools", "mcp__rby1__*",
           "--output-format", "stream-json", "--verbose"]
    if model:
        cmd += ["--model", model]
    t0 = time.time()
    proc = subprocess.run(cmd, capture_output=True, text=True, timeout=300)
    calls, errors, result, usage = [], 0, "", {}
    for line in proc.stdout.splitlines():
        try:
            ev = json.loads(line)
        except json.JSONDecodeError:
            continue
        content = (ev.get("message") or {}).get("content") or []
        for c in content if isinstance(content, list) else []:
            if c.get("type") == "tool_use":
                calls.append({"name": c["name"].removeprefix("mcp__rby1__"), "input": c.get("input")})
            if c.get("type") == "tool_result" and c.get("is_error"):
                errors += 1
        if ev.get("type") == "result":
            result, usage = ev.get("result", ""), ev.get("usage", {})
    return {"answer": result.strip(), "tool_calls": calls, "tool_errors": errors,
            "seconds": round(time.time() - t0, 1),
            "output_tokens": usage.get("output_tokens"), "stderr": proc.stderr[-500:]}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("evaluation")
    ap.add_argument("mcp_config")
    ap.add_argument("--model", default=None)
    args = ap.parse_args()
    pairs = [(q.findtext("question").strip(), q.findtext("answer").strip())
             for q in ET.parse(args.evaluation).getroot().iter("qa_pair")]
    rows = []
    for k, (q, a) in enumerate(pairs, 1):
        r = run_one(q, args.mcp_config, args.model)
        r.update(question=q, expected=a,
                 correct=all(x.lower() in r["answer"].lower() for x in a.split("|")))
        rows.append(r)
        print(f"[{k}/{len(pairs)}] {'OK ' if r['correct'] else 'BAD'} {r['seconds']:5.1f}s "
              f"calls={len(r['tool_calls'])} err={r['tool_errors']} | {q[:60]} -> {r['answer'][:80]!r}",
              flush=True)
    n = len(rows)
    summary = {"correct": sum(r["correct"] for r in rows), "total": n,
               "mean_tool_calls": round(sum(len(r["tool_calls"]) for r in rows) / n, 2),
               "tool_errors": sum(r["tool_errors"] for r in rows),
               "mean_seconds": round(sum(r["seconds"] for r in rows) / n, 1)}
    out = pathlib.Path(args.evaluation).with_suffix(f".result_{time.strftime('%Y%m%d_%H%M%S')}.json")
    out.write_text(json.dumps({"summary": summary, "rows": rows}, ensure_ascii=False, indent=1))
    print(json.dumps(summary), "->", out)


if __name__ == "__main__":
    main()
