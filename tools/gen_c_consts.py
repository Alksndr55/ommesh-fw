"""Generate src/include/mc_consts.h directly from include/*.inc (Single Source of Truth)."""
import argparse
import pathlib
import re
import sys

ROOT = pathlib.Path(__file__).resolve().parent.parent
INC_FILES = [
    "meshcore_consts.inc",
    "board_desc_consts.inc",
    "ui_consts.inc",
    "ble_consts.inc",
    "ota_consts.inc",
    "proto_consts.inc",
    "wifi_consts.inc",
]
OUT_FILES = [
    ROOT / "src" / "include" / "mc_consts.h",
]


def render_consts() -> tuple[str, int]:
    lines = [
        "/* AUTO-GENERATED from include/ .inc files by tools/gen_c_consts.py — DO NOT EDIT */",
        "#ifndef MC_CONSTS_H",
        "#define MC_CONSTS_H",
        "",
    ]
    seen = set()
    for fn in INC_FILES:
        p = ROOT / "include" / fn
        lines.append(f"/* === From include/{fn} === */")
        for raw in p.read_text(encoding="utf-8").splitlines():
            m = re.match(r"^\s*\.equ\s+([A-Za-z_][A-Za-z0-9_]*)\s*,\s*([^/\n;]+)", raw)
            if not m:
                continue
            name, val = m.group(1), m.group(2).strip()
            if name in seen:
                continue
            seen.add(name)
            lines.append(f"#define {name:<32s} ({val})")
        lines.append("")
    lines.append("#endif /* MC_CONSTS_H */")
    return "\n".join(lines) + "\n", len(seen)


def check_consts() -> int:
    content, count = render_consts()
    stale = []
    for out in OUT_FILES:
        if not out.is_file() or out.read_text(encoding="utf-8") != content:
            stale.append(out)
    dup_test_hdr = ROOT / "tests" / "mc_consts.h"
    if dup_test_hdr.exists():
        print(f"[FAIL] Duplicate generated header exists: {dup_test_hdr} (delete it; tests use src/include/mc_consts.h)", file=sys.stderr)
        return 1
    if stale:
        for out in stale:
            print(f"[FAIL] Out-of-sync generated header: {out} — run `python tools/gen_c_consts.py`", file=sys.stderr)
        return 1
    print(f"[OK] Generated constants in sync ({count} constants)")
    return 0


def main():
    ap = argparse.ArgumentParser(description="Generate or verify src/include/mc_consts.h from include/*.inc")
    ap.add_argument("--check", action="store_true", help="Fail with exit code 1 if generated header is out of sync")
    args = ap.parse_args()
    if args.check:
        raise SystemExit(check_consts())
    content, count = render_consts()
    for out in OUT_FILES:
        out.parent.mkdir(parents=True, exist_ok=True)
        # Explicit LF: the generated header is committed and must not churn between
        # Windows (os.linesep) and Unix checkouts.
        out.write_text(content, encoding="utf-8", newline="\n")
        print(f"[OK] Generated {out} ({count} constants)")


if __name__ == "__main__":
    main()
