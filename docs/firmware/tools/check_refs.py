#!/usr/bin/env python3
"""Check code references in firmware docs. See README 'Cara membaca rujukan kode'."""
import os, re, sys

INLINE = re.compile(r"`([\w./-]+\.(?:c|h|js|yaml|md)):(\d+)(?:-(\d+))?")
QHEAD = re.compile(r"^//\s*([\w./-]+\.(?:c|h|js|yaml|md)):(\d+)(?:-(\d+))?\s*$")
SECTIONS = ["Konsep", "Matematika", "Bedah kode", "Setting terkait", "Yang dicek di firmware Anda"]
CHAPTER = re.compile(r"^0[0-8]-.*\.md$")
MAX_QUOTE = 40
# units-hint heuristic: a prose line with a number next to P / I / D / rate
# (e.g. "P=40", "rate 200") and no unit word on that line. Warning only.
GAIN_NUM = re.compile(r"\b[PID]\s*[=:]?\s*\d")
RATE_NUM = re.compile(r"\brate\s*[=:]?\s*\d", re.I)
UNIT_WORD = re.compile(r"deg|°|dps|\bcm|\bm\b|\bm/s|Hz|µs|\bus\b|\bms\b|%|tanpa satuan|unitless", re.I)
FENCE = re.compile(r"^(\s*)(`{3,}|~{3,})")
PATHLINE = re.compile(r"[\w./-]+\.(?:c|h|js|yaml|md):\d")

_cache = {}


def _lines(path):
    if path not in _cache:
        with open(path, encoding="utf-8", errors="replace") as f:
            _cache[path] = [l.rstrip() for l in f.read().split("\n")]
            if _cache[path] and _cache[path][-1] == "":
                _cache[path].pop()
    return _cache[path]


def _resolve(path, src_root, cfg_root):
    if path.startswith("configurator/"):
        return os.path.join(cfg_root, path[len("configurator/"):])
    return os.path.join(src_root, path)


def _ref(where, path, a, b, src_root, cfg_root):
    """Validate a ref; return (errors, source lines or None)."""
    full = _resolve(path, src_root, cfg_root)
    if not os.path.isfile(full):
        return [f"{where}: ref-missing {path}"], None
    src = _lines(full)
    end = int(b or a)
    if int(a) < 1 or end < int(a) or end > len(src):
        return [f"{where}: ref-range {path}:{a}{'-' + b if b else ''} (file has {len(src)} lines)"], None
    return [], src[int(a) - 1:end]


def check_file(md, src_root, cfg_root):
    errs, h2s = [], []
    base = os.path.basename(md)
    with open(md, encoding="utf-8") as f:
        lines = f.read().split("\n")
    i = 0
    while i < len(lines):
        line, n = lines[i], i + 1
        fm = FENCE.match(line)
        if fm:
            indent, mark = len(fm.group(1)), fm.group(2)
            close = re.compile(r"^\s*" + re.escape(mark[0]) + "{%d,}\\s*$" % len(mark))
            j = i + 1
            while j < len(lines) and not close.match(lines[j]):
                j += 1
            if j >= len(lines):
                errs.append(f"{md}:{n}: fence-unclosed")
                break
            body = [re.sub(r"^\s{0,%d}" % indent, "", l).rstrip() for l in lines[i + 1:j]]
            m = QHEAD.match(body[0]) if body else None
            if m:
                path, a, b = m.groups()
                e, want = _ref(f"{md}:{n + 1}", path, a, b, src_root, cfg_root)
                errs += e
                got = body[1:]
                if len(got) > MAX_QUOTE:
                    errs.append(f"{md}:{n + 1}: quote-too-long {len(got)} lines (max {MAX_QUOTE})")
                elif want is not None and got != want:
                    errs.append(f"{md}:{n + 1}: quote-mismatch {path}:{a}{'-' + b if b else ''}")
            elif body and body[0].lstrip().startswith(("//", "/*", "#")) and PATHLINE.search(body[0]):
                errs.append(f"{md}:{n + 1}: quote-header malformed, expected '// path:N' or '// path:N-M'")
            i = j + 1
            continue
        if line.startswith("## "):
            h2s.append(line[3:].strip())
        for m in INLINE.finditer(line):
            errs += _ref(f"{md}:{n}", *m.groups(), src_root, cfg_root)[0]
        if (GAIN_NUM.search(line) or RATE_NUM.search(line)) and not UNIT_WORD.search(line):
            errs.append(f"{md}:{n}: units-hint number next to P/I/D/rate with no unit word")
        i += 1
    if CHAPTER.match(base) and h2s != SECTIONS:
        errs.append(f"{md}:1: sections expected {SECTIONS}, got {h2s}")
    return errs


def check(md_paths, src_root, cfg_root):
    errs = []
    for p in md_paths:
        errs += check_file(p, src_root, cfg_root)
    return errs


def errors_only(errs):
    return [e for e in errs if " units-hint " not in e]


if __name__ == "__main__":
    root = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))
    out = check(sys.argv[1:], os.path.join(root, "inav-src"), os.path.join(root, "configurator"))
    print("\n".join(out))
    sys.exit(1 if errors_only(out) else 0)
