#!/usr/bin/env python3
"""Consistency check of the page translations and of the API codes.

The page (web/index.html) is written in English and translated by an
English-keyed dictionary (const FR). A wording change on one side fails
silently at run time, so this script checks, without a browser:

- every t('...') literal and every static text of the page has a French entry,
  and every French entry is used (no orphans), with the same {n} placeholders;
- the error codes sent by the firmware (web.cpp, ne356_settings.cpp) and the
  simulator (mock/mock_server.py) are all known to the page (ERRS);
- the journal note codes are the same in the firmware, the page and the mock;
- the failed command results have a text (CMDE);
- the settings hints of the firmware have a French entry;
- no French is left in the code outside the dictionary.

Usage: python3 tools/check_i18n.py [firmware/ne356_web]   (exit 1 on error)
"""
import html.parser
import pathlib
import re
import sys

ROOT = pathlib.Path(sys.argv[1] if len(sys.argv) > 1 else pathlib.Path(__file__).resolve().parent.parent)
PAGE = (ROOT / "web/index.html").read_text(encoding="utf-8")
WEB = (ROOT / "src/web.cpp").read_text(encoding="utf-8")
MAIN = (ROOT / "src/main.cpp").read_text(encoding="utf-8")
SETS = (ROOT / "lib/ne356/ne356_settings.cpp").read_text(encoding="utf-8")
MODEL = (ROOT / "lib/ne356/ne356_model.cpp").read_text(encoding="utf-8")
CMD = (ROOT / "lib/ne356/ne356_cmd.cpp").read_text(encoding="utf-8")
MOCK = (ROOT / "mock/mock_server.py").read_text(encoding="utf-8")

# Static texts that read the same in both languages.
SAME = {"NE356", "EN", "FR", "Bus", "230 V", "OK", "Pause", "Version", "Confirmation", "Sections", "Language",
        "1 h", "6 h", "24 h", "req", "rep", "tx", "scr", "bad", "—", "RESET", "B1", "B2"}

errors = []


def err(msg):
    errors.append(msg)


def unescape(s):
    return re.sub(r"\\(.)", r"\1", s)


def block(src, start, end):
    i = src.index(start)
    return src[i:src.index(end, i)]


script = PAGE[PAGE.index("<script>"):]
fr_src = block(script, "const FR={", "};\n")
FR = {unescape(k): unescape(v) for k, v in re.findall(r'"((?:\\.|[^"\\])*)":"((?:\\.|[^"\\])*)"', fr_src)}
code = script.replace(fr_src, "")

# ---- t() literals
used = set()
for q in ("'", '"'):
    for m in re.finditer(r"\bt\(\s*" + q + r"((?:\\.|[^" + q + r"\\])*)" + q, code):
        used.add(unescape(m.group(1)))
for k in sorted(used - FR.keys()):
    err(f"t() without French: {k!r}")


# ---- static HTML (before the script)
class Static(html.parser.HTMLParser):
    def __init__(self):
        super().__init__(convert_charrefs=True)
        self.texts, self.skip = set(), 0

    def handle_starttag(self, tag, attrs):
        if tag in ("code", "noscript", "style", "script"):
            self.skip += 1
        for k, v in attrs:
            if k == "aria-label" and v:
                self.texts.add(v.strip())

    def handle_endtag(self, tag):
        if tag in ("code", "noscript", "style", "script"):
            self.skip -= 1

    def handle_data(self, data):
        s = data.strip()
        if s and not self.skip and re.search(r"[A-Za-z]", s):
            self.texts.add(s)


p = Static()
p.feed(PAGE[:PAGE.index("<script>")])
static = p.texts
for s in sorted(static - FR.keys() - SAME):
    err(f"static text without French: {s!r}")

# ---- firmware settings hints (sent as "hint", translated with t(r.hint))
hints = set(re.findall(r', (?:nullptr|\w+), \d+,\s*"([^"]+)"\}', SETS)) | set(re.findall(r'\bfail\(r, "\w+", [^,]+, "([^"]+)"\)', SETS))
hints.discard("invalid JSON")
for h in sorted(hints - FR.keys()):
    err(f"settings hint without French: {h!r}")

for k in sorted(FR.keys() - used - static - hints):
    err(f"French entry never used: {k!r}")
for k, v in FR.items():
    if set(re.findall(r"\{\d\}", k)) != set(re.findall(r"\{\d\}", v)):
        err(f"placeholders differ: {k!r} -> {v!r}")


# ---- error codes
def keys_of(name):
    return set(re.findall(r"(\w+):t\(", block(code, f"const {name}={{", "};")))


ERRS, CMDE, NOTES = keys_of("ERRS"), keys_of("CMDE"), set(re.findall(r"(\w+):(?:t\(|')", block(code, "const NOTES={", "};")))
fw_codes = set(re.findall(r'sendError\(\d+, "(\w+)"', WEB))
fw_codes |= set(re.findall(r'\bcode = "(\w+)"', WEB))
fw_codes |= set(re.findall(r'otaError = "(\w+)"', WEB))
fw_codes |= set(re.findall(r'\bfail\(r, "(\w+)"', SETS))
mock_codes = set(re.findall(r'_(?:refuse|err)\(\d+, "(\w+)"', MOCK)) | set(re.findall(r'settings_error\("(\w+)"', MOCK))
mock_codes |= set(re.findall(r'"code": "(\w+)"', MOCK))
handled = ERRS | {"bad_value"}  # bad_value: the hint is shown
for c in sorted(fw_codes - handled):
    err(f"firmware error code unknown to the page: {c}")
for c in sorted(mock_codes - handled):
    err(f"mock error code unknown to the page: {c}")
for c in sorted(mock_codes - fw_codes):
    err(f"mock error code not sent by the firmware: {c}")
for c in sorted(ERRS - fw_codes):
    err(f"page error code never sent by the firmware: {c}")

# ---- notes
fw_notes = re.findall(r'"(\w+)"', block(MODEL, "NOTE_NAMES[NOTE_COUNT] = {", "};"))
mock_notes = re.findall(r'^    "(\w+)": "', block(MOCK, "NOTE_TEXTS = {", "}\n"), re.M)
if set(fw_notes) != NOTES:
    err(f"note codes, firmware vs page: {sorted(set(fw_notes) ^ NOTES)}")
if fw_notes != mock_notes:
    err(f"note codes, firmware vs mock (same order): {fw_notes} / {mock_notes}")
fw_texts = re.findall(r'"([^"]*)"', block(MODEL, "NOTE_TEXTS[NOTE_COUNT] = {", "};"))
mock_texts = [unescape(x) for x in re.findall(r'^    "\w+": "((?:\\.|[^"\\])*)"', block(MOCK, "NOTE_TEXTS = {", "}\n"), re.M)]
if [x.replace("%s", "{}") for x in fw_texts] != mock_texts:
    err("note texts differ between firmware and mock")

# ---- command results
results = set(re.findall(r'return "(\w+)";', block(CMD, "const char* cmd_result_name", "\n}\n")))
for r in sorted(results - CMDE - {"ok", "none", "side_effect"}):
    err(f"command result without text (CMDE): {r}")

# ---- French left outside the dictionary
ACC = re.compile(r"[éèêëàâçùûôîïœÉÈÀÇ«»]")
for name, src in (("index.html (script)", code), ("index.html (static)", PAGE[:PAGE.index("<script>")]),
                  ("web.cpp", WEB), ("main.cpp", MAIN), ("ne356_settings.cpp", SETS), ("ne356_model.cpp", MODEL),
                  ("ne356_cmd.cpp", CMD), ("mock_server.py", MOCK)):
    for i, line in enumerate(src.splitlines(), 1):
        if ACC.search(line):
            err(f"French character in {name}:{i}: {line.strip()[:100]}")

print(f"{len(FR)} French entries, {len(used)} t() keys, {len(static)} static texts, "
      f"{len(fw_codes)} firmware error codes, {len(fw_notes)} note codes")
for e in errors:
    print("ERROR", e)
sys.exit(1 if errors else 0)
