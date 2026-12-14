#!/usr/bin/env python3
"""srf_perf / ros2_perf JSON 두 개를 나란히 놓은 Markdown 표로 만든다.

usage: compare.py a.json b.json [--labels SRF,ROS 2] [--out results.md]
  "a가" 열은 a가 b보다 몇 배 빠른지(또는 정확한지) 보여 준다.
"""
import json
import sys

LOWER_IS_BETTER = {"us", "ns/msg", "ns/op", "us/msg", "us/scan"}


def load(path):
    with open(path) as f:
        return {r["name"]: r for r in json.load(f)["results"]}


def number(value):
    return f"{value:.2f}" if value >= 0.1 else f"{value:.3g}"


def cell(r):
    if r is None:
        return "—"
    text = number(r["value"])
    if "p99" in r:
        text += f" (p99 {r['p99']:.1f})"
    return text


def main():
    argv = sys.argv[1:]
    out = argv[argv.index("--out") + 1] if "--out" in argv else None
    labels = argv[argv.index("--labels") + 1].split(",") if "--labels" in argv else ["SRF", "ROS 2"]
    args = [a for i, a in enumerate(argv) if not a.startswith("--") and (i == 0 or argv[i - 1] not in ("--out", "--labels"))]
    srf, ros = load(args[0]), load(args[1])
    lines = [f"| 시나리오 | 단위 | {labels[0]} | {labels[1]} | {labels[0]}가 |", "|---|---|---:|---:|---:|"]
    for name in list(srf) + [n for n in ros if n not in srf]:
        s, r = srf.get(name), ros.get(name)
        unit = (s or r)["unit"]
        verdict = "—"
        if s and r and s["value"] > 0 and r["value"] > 0:
            ratio = r["value"] / s["value"] if unit in LOWER_IS_BETTER else s["value"] / r["value"]
            verdict = f"{ratio:.1f}× {'빠름' if ratio >= 1 else '느림'}" if unit != "us" or "jitter" not in name else \
                f"{ratio:.1f}× {'정확' if ratio >= 1 else '부정확'}"
        lines.append(f"| `{name}` | {unit} | {cell(s)} | {cell(r)} | {verdict} |")
    table = "\n".join(lines)
    print(table)
    if out:
        with open(out, "w") as f:
            f.write(table + "\n")


if __name__ == "__main__":
    main()
