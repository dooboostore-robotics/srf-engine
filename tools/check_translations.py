#!/usr/bin/env python3
"""한 레포의 글 검사: check_translations.py [--korean] 레포 [키의 앞머리]   (앞머리는 보통 레포 폴더의 이름, --korean: 소스의 한국어는 세기만 한다)
artifacts/lang/*.yaml 과 소스 (C++ · js · ts) 를 맞춰 본다: 없는 키, 안 쓰는 키, 빠진 번역, 다른 자리표, 값의 개수, 키가 아닌 글, 소스에 남은 한국어."""
import json
import pathlib
import re
import sys

STRING = r'"(?:[^"\\\n]|\\.)*"'
COMMENT = re.compile(STRING + r"|'(?:[^'\\\n]|\\.)'|//[^\n]*|/\*.*?\*/", re.S)
JS_COMMENT = re.compile(r"'(?:[^'\\\n]|\\.)*'|" + STRING + r"|`(?:[^`\\]|\\.)*`|//[^\n]*|/\*.*?\*/", re.S)
CALL = re.compile(r"(?<![.\w])(?:i18n::|srf_engine::i18n::)?(tr_later|english|tr|text|both|Error(?:Of<[^()]*?>)?(?:\s+\w+)?)\(|\b(fail|say)\(")
PRINTF = re.compile(r"\b(?:f|sn)?printf\([^;]*$")
SPEC = re.compile(r"%(?:(\d+)\$)?([-+ #0-9.*']*)((?:hh|h|ll|l|j|z|t|L)?[diouxXeEfFgGaAcsp%])")
QT = re.compile(r"%([1-9]\d?)(?!\.[\d*]|[\d$hljztLdiouxXeEfFgGaAcsp])")  # QString 의 %1
WIRE = "진단을 꺼 두었다"  # srf_engine::DIAGNOSTIC_OFF: 받는 쪽이 견주는 낱말이라 옮기지 않는다
SKIP = ("tests", "vendor", "_deps", "node_modules", "dist")


def specs(text):
    found, at = {int(index): "qt" for index in QT.findall(text)}, 1
    for index, flags, kind in SPEC.findall(QT.sub("", text)):
        if kind == "%":
            continue
        for _ in range(flags.count("*")):
            found[at] = "*"
            at += 1
        found[int(index) if index else at] = kind
        at += 0 if index else 1
    return found


def table(path, problems):
    """{키: 글}. 이 파일들은 한 줄에 글 하나다"""
    out, inside = {}, False
    for number, line in enumerate(path.read_text(encoding="utf-8").splitlines(), 1):
        if not line.strip() or line.lstrip().startswith("#"):
            continue
        row = re.fullmatch(r'  ("(?:[^"\\]|\\.)*"): ("(?:[^"\\]|\\.)*")', line)
        if line == "translation:":
            inside = True
        elif row and inside:
            key = json.loads(row[1])
            if key in out:
                problems.append(f"{path.name}:{number}: the same key twice: {key}")
            out[key] = json.loads(row[2])
        elif not (line == "extends: ./default.yaml" and path.name != "default.yaml"):
            problems.append(f'{path.name}:{number}: not a line of the form   "key": "text"')
    return out


def arguments(code, at):
    """여는 괄호 뒤부터 짝이 맞는 괄호까지의 인자들"""
    out, depth, begin, i = [], 0, at, at
    while i < len(code):
        quoted = re.compile(r"\"(?:[^\"\\]|\\.)*\"|'(?:[^'\\]|\\.)*'|`(?:[^`\\]|\\.)*`", re.S).match(code, i)
        if quoted:
            i = quoted.end()
            continue
        if code[i] in "([{":
            depth += 1
        elif code[i] in ")]}":
            if depth == 0:
                break
            depth -= 1
        elif code[i] == "," and depth == 0:
            out.append(code[begin:i].strip())
            begin = i + 1
        i += 1
    return [a for a in out + [code[begin:i].strip()] if a]


def sources(repo):
    for path in sorted(repo.rglob("*")):
        parts = path.relative_to(repo).parts
        if parts[0] == "bench" or any(p in SKIP or p.startswith("build") for p in parts):
            continue
        if path.suffix in (".cpp", ".hpp", ".mm") and path.name != "i18n.cpp" and path.parent.name != "i18n":
            yield path, COMMENT.sub(lambda m: " " if m[0][0] == "/" else m[0], path.read_text(encoding="utf-8")).replace(WIRE, "")
        elif path.suffix in (".js", ".ts") and path.name != "i18n.ts" and ("www" in parts or parts[:4] == ("src", "web", "front", "src") or parts[:2] == ("viz", "web")):
            yield path, JS_COMMENT.sub(lambda m: " " if m[0][0] == "/" else re.sub(r"/\*[^\n]*?\*/" + (r"|//[^\n]*" if "gl_" in m[0] else ""), "", m[0]) if m[0][0] == "`" else m[0], path.read_text(encoding="utf-8")).replace(WIRE, "")


def main():
    args = [a for a in sys.argv[1:] if a != "--korean"]
    repo = pathlib.Path(args[0]).resolve()
    name = args[1] if len(args) > 1 else repo.name
    problems, korean, used = [], [], set()
    folder = repo / "artifacts/lang"
    original = table(folder / "default.yaml", problems)
    key_form = re.compile(r"[\"'`](" + re.escape(name) + r"\.[a-z0-9_]+\.[a-z0-9_]+)[\"'`]")
    any_key = re.compile(r"[\"'`][a-z0-9_-]+\.[a-z0-9_]+\.[a-z0-9_]+[\"'`]")
    for path, code in sources(repo):
        at, web = path.relative_to(repo), path.suffix in (".js", ".ts")
        used.update(key_form.findall(code))
        korean += [f"Korean in the source: {at}: {line.strip()[:80]}" for line in re.findall(r"[^\n]*[가-힣][^\n]*", code)]
        for m in CALL.finditer(code):
            function = m[1] or m[2]
            if function == "text" and (web or "ftxui" in code and "i18n::" not in m[0]):  # 그쪽의 text("…") 은 그리는 것이다
                continue
            if web and function != "tr" or function in ("fail", "say") and web:
                continue
            args = arguments(code, m.end())
            place = 1 if function in ("fail", "say") else 0
            if len(args) <= place or not re.search(r"[\"'`]", args[place]) or CALL.search(args[place]):  # 안의 부름은 따로 본다
                continue
            if not any_key.search(args[place]):
                words = re.sub(r"[\"'`]", "", args[place])
                if re.fullmatch(r"(?:\s*" + STRING + r")+|'[^']*'", args[place]) and re.search("[A-Za-z]{2}", SPEC.sub("", words)) and words[0] != "#" and not re.search("[가-힣]", words) and (function != "text" or " " in words):  # "#rrggbb" = 색, text("칸") = 다른 클래스의 것
                    problems.append(f"a text without a key: {args[place][:80]} ({at})")
                continue
            for key in key_form.findall(args[place]):
                if key not in original:
                    problems.append(f"no such key: {key} ({at})")
                wants, gives = specs(original.get(key, "")), 0 if function == "say" else len(args) - place - 1
                if "qt" in wants.values() or key not in original:
                    continue
                if function in ("tr", "tr_later", "english") and not web:
                    if wants and PRINTF.search(code[max(0, m.start() - 200):m.start()]):
                        problems.append(f"printf(tr({key})) is not checked, print text({key}, …) ({at})")
                elif len(wants) != gives:
                    problems.append(f"{key} takes {len(wants)} values and gets {gives} ({at})")
    problems += [f"not used any more: {key}" for key in original if key not in used]
    for path in sorted(folder.glob("*.yaml")):
        own = table(path, problems) if path.name != "default.yaml" else {}
        if own or path.stem not in ("default", "en"):
            problems += [f"{path.name}: not translated: {key}" for key in original if key not in own]
        problems += [f"{path.name}: no such key in default.yaml: {key}" for key in own if key not in original]
        problems += [f"{path.name}: placeholders differ: {key}: {original[key]!r} -> {text!r}" for key, text in own.items() if key in original and specs(original[key]) != specs(text)]
    problems += [f"a lone % beside %1, the program leaves this out: {key}" for key, text in original.items() if QT.search(text) and "%" in QT.sub("", text).replace("%%", "")]
    if "--korean" not in sys.argv:
        problems += korean
    print("\n".join(problems))
    print(f"{name}: {len(original)} texts, {len(problems)} problems, {len(korean)} lines with Korean")
    return 1 if problems else 0


if __name__ == "__main__":
    sys.exit(main())
