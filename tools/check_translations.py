#!/usr/bin/env python3
"""한 레포의 번역 검사: check_translations.py 레포 [다른 레포 ...]   (첫 레포만 검사하고, 나머지와는 같은 영어의 번역이 같은지만 본다)
소스에서 옮길 글 (tr · tr_later · text · Error · fail · system_log · 로거) 을 뽑아 lang/ko.json 과 맞춰 본다: 빠진 번역, 안 쓰는 번역, 다른 자리표, 소스에 남은 한국어 글."""
import json
import pathlib
import re
import sys

STRING = r'(?:"(?:[^"\\]|\\.)*"\s*)+'
CALL = re.compile(r'(?<!\.)\b(?:tr|tr_later|text|Error(?:Of<[^()]*?>)?(?:\s+\w+)?)\(\s*(' + STRING + r')(?:,\s*("(?:[^"\\]|\\.)*")\s*\))?'
                  r'|\bsystem_log\([^"]*?"[^"]*"[^"]*?,\s*(' + STRING + r')'
                  r'|\bfail\((?:[^"();,]*|"[^"]*"),\s*(' + STRING + r')'  # ConfigNode::fail(칸, "…", …)
                  r'|\b(?:debug|info|warn|error|fatal)(?:_once|_throttle)?\((?:[^"();]*,)?\s*(' + STRING + r')')
CHOICE = re.compile(r'\b(?:text\(|fail\((?:[^"();,]*(?:\(\))?|"[^"]*"),)[^"?;]*\?\s*("(?:[^"\\]|\\.)*")\s*:\s*("(?:[^"\\]|\\.)*")')  # text(n == 1 ? "…" : "…", …)
COMMENT = re.compile(r'"(?:[^"\\\n]|\\.)*"|//[^\n]*|/\*.*?\*/', re.S)
SPEC = re.compile(r"%(?:(\d+)\$)?[-+ #0-9.*']*((?:hh|h|ll|l|j|z|t|L)?[diouxXeEfFgGaAcsp%])")
QT = re.compile(r"%([1-9]\d?)(?!\.[\d*]|[\d$hljztLdiouxXeEfFgGaAcsp])")  # QString 의 %1
JS_CALL = re.compile(r"\btr\(\s*'((?:[^'\\]|\\.)*)'")
JS_COMMENT = re.compile(r"'(?:[^'\\\n]|\\.)*'|\"(?:[^\"\\\n]|\\.)*\"|`(?:[^`\\]|\\.)*`|//[^\n]*|/\*.*?\*/", re.S)
HTML = re.compile(r"<\w+[^>]*\bdata-t\b[^>]*>([^<]*)")
WIRE = "진단을 꺼 두었다"  # srf_engine::DIAGNOSTIC_OFF: 받는 쪽이 견주는 낱말이라 옮기지 않는다
ESCAPES = {"n": "\n", "t": "\t", "r": "\r", "0": "\0"}


def unescape(text):
    return re.sub(r"\\(.)", lambda m: ESCAPES.get(m[1], m[1]), text)


def value(literals):
    return unescape("".join(re.findall(r'"((?:[^"\\]|\\.)*)"', literals)))


def specs(text):
    found, at = {int(index): "qt" for index in QT.findall(text)}, 1
    text = QT.sub("", text)
    for index, kind in SPEC.findall(text):
        if kind != "%":
            found[int(index) if index else at] = kind
            at += 0 if index else 1
    return found


def sources(repo):
    for path in sorted(repo.rglob("*")):
        parts = path.relative_to(repo).parts
        if path.suffix in (".cpp", ".hpp", ".mm") and not any(p in ("tests", "vendor", "_deps") or p.startswith("build") for p in parts):
            yield path


def web(repo, keys, korean):
    """웹의 글: js · ts 의 tr('…') 과 html 의 data-t (첫 글 · title · aria-label). pin.html 은 표를 못 읽어서 두 언어를 안에 적는다. parts.js 는 web/src 로 만든 것이라 그 소스를 본다"""
    for path in sorted(p for kind in ("*.js", "*.ts", "*.html") for p in repo.rglob(kind)):
        at = path.relative_to(repo)
        if path.name in ("i18n.js", "pin.html", "parts.js") or "www" not in at.parts and at.parts[:2] != ("web", "src") or any(p in ("vendor", "_deps", "node_modules") or p.startswith("build") for p in at.parts):
            continue
        code = path.read_text(encoding="utf-8")
        if path.suffix == ".html":
            for m in HTML.finditer(code):
                for text in [m[1].strip(), *re.findall(r'\b(?:title|aria-label)="([^"]*)"', m[0])]:
                    if re.search("[A-Za-z]{2}", text):
                        keys.setdefault(text, at)
        else:
            code = JS_COMMENT.sub(lambda m: " " if m[0][0] == "/" else re.sub(r"//[^\n]*", "", m[0]) if m[0][0] == "`" and "gl_" in m[0] else m[0], code)
            for m in JS_CALL.finditer(code):
                keys.setdefault(unescape(m[1]), at)
        korean += [f"{at}: {m[0][:80]}" for m in re.finditer(r"[^\n]*[가-힣][^\n]*", re.sub(r"/\*[^\n]*?\*/", "", code).replace(WIRE, ""))]  # 글 안의 CSS 주석은 뺀다


def used(repo):
    keys, korean, known = {}, [], table(repo)
    web(repo, keys, korean)
    for path in sources(repo):
        if path.name in ("i18n.hpp", "i18n.cpp"):
            continue
        code = COMMENT.sub(lambda m: m[0] if m[0][0] == '"' else " ", path.read_text(encoding="utf-8")).replace(WIRE, "")
        for m in re.finditer(r'"(?:[^"\\\n]|\\.)*"', code):
            if re.search("[가-힣]", m[0]) and path.relative_to(repo).parts[0] not in ("tools", "bench"):
                korean.append(f"{path.relative_to(repo)}: {m[0][:80]}")
        if "ftxui" in code:  # 그쪽의 text("…") 은 그리는 것이다
            code = re.sub(r"(?<!i18n::)\btext\(", "ftxui_text(", code)
        for m in CALL.finditer(code):
            text = value(m[1] or m[3] or m[4] or m[5])
            if m[2] and m[0].startswith("tr("):
                text = value(m[2]) + "|" + text
            if text in known or re.search("[A-Za-z]{2}", SPEC.sub("", text)) and text[0] != "#":  # "#rrggbb" = 색
                keys.setdefault(text, path.relative_to(repo))
        for m in CHOICE.finditer(code):
            keys.setdefault(value(m[1]), path.relative_to(repo))
            keys.setdefault(value(m[2]), path.relative_to(repo))
    return keys, korean


def table(repo):
    path = repo / "lang/ko.json"
    pairs = json.loads(path.read_text(encoding="utf-8"), object_pairs_hook=list) if path.exists() else []
    if len({k for k, _ in pairs}) != len(pairs):
        print(f"{path}: the same key twice")
        sys.exit(1)
    return dict(pairs)


def main():
    repo, *others = [pathlib.Path(a).resolve() for a in sys.argv[1:]]
    keys, korean = used(repo)
    ko = table(repo)
    problems = [f"not translated: {k!r} ({at})" for k, at in keys.items() if k not in ko]
    problems += [f"not used any more: {k!r}" for k in ko if k not in keys]
    problems += [f"placeholders differ: {k!r} -> {v!r}" for k, v in ko.items() if specs(k.split("|")[-1]) != specs(v)]
    problems += [f"a lone % beside %1, the program leaves this out: {k!r}" for k in ko if QT.search(k) and "%" in QT.sub("", k).replace("%%", "")]
    problems += [f"Korean in the source: {k}" for k in korean]
    for other in others:
        problems += [f"translated differently in {other.name}: {k!r}" for k, v in table(other).items() if ko.get(k, v) != v]
    print("\n".join(problems))
    print(f"{repo.name}: {len(keys)} texts, {len(problems)} problems")
    return 1 if problems else 0


if __name__ == "__main__":
    sys.exit(main())
