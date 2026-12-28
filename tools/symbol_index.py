"""Cross-ISA assembly symbol index, call-graph, outline, board & constant lookup tool.

Helps developers and AI agents jump straight to any function, caller, internal
section, board pinout, or struct offset across ARM, RV32, and Xtensa without
scanning multi-thousand-line .S files.

Examples:
    python tools/symbol_index.py mc_timesync_verify_token
    python tools/symbol_index.py --file repeater_cli
    python tools/symbol_index.py --largest 20
    python tools/symbol_index.py --refs mc_ui_btn_event
    python tools/symbol_index.py --outline app_main --arch arm --file companion
    python tools/symbol_index.py --board all
    python tools/symbol_index.py --board t114
    python tools/symbol_index.py --const BTN
    python tools/symbol_index.py --write-doc
"""
import argparse
from collections import defaultdict
import json
import re
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
ARCHES = ("arm", "rv32", "xtensa")
SUBDIR_ORDER = ("crypto", "core", "ota", "ble", "proto", "radio", "hal", "hal_esp32", "app")

RE_GLOB = re.compile(r"^\s*\.glob(?:al|l)\s+([A-Za-z_][A-Za-z0-9_]*)")
RE_LABEL = re.compile(r"^\s*([A-Za-z_][A-Za-z0-9_]*)\s*:")
RE_LOCAL_LABEL = re.compile(r"^\s*(\.L[A-Za-z0-9_]+)\s*:")
RE_TYPE_FUNC = re.compile(r"^\s*\.type\s+([A-Za-z_][A-Za-z0-9_]*)\s*,\s*[@%]function\b")
RE_SIZE = re.compile(r"^\s*\.size\s+([A-Za-z_][A-Za-z0-9_]*)\s*,")
RE_SECTION = re.compile(r"^\s*(?:\.section\s+([^\s,]+)|\.(text|bss|data|rodata)\b)")
RE_EQU = re.compile(
    r"^\s*(?:\.(?:equ|set)\s+([A-Za-z_][A-Za-z0-9_]*)\s*,\s*([^/;#*\r\n]+)|"
    r"#define\s+([A-Za-z_][A-Za-z0-9_]*)\s+([^/\r\n]+))"
)
RE_INLINE_COMMENT = re.compile(r"/\*\s*(.*?)\s*\*/|//\s*(.*)")

# Call instructions across ARM Thumb-2, RV32IMAC, and Xtensa LX7 (matched per ;-separated stmt)
RE_CALL = re.compile(
    r"^\s*(?:bl(?:\.w)?|blx|call(?:0|4|8|12)?|tail|jal\s+[A-Za-z0-9_]+\s*,)\s+([A-Za-z_][A-Za-z0-9_]*)\b"
)
# Reference-capable instructions (calls, jumps, address loads, data pointers)
RE_ADDR_REF = re.compile(
    r"^\s*(?:bl(?:\.w)?|blx|b(?:\.w)?|call(?:0|4|8|12)?|tail|j|jal\s+[A-Za-z0-9_]+\s*,|"
    r"la\s+[A-Za-z0-9_]+\s*,|ldr\s+[A-Za-z0-9_]+\s*,\s*=|movi\s+[A-Za-z0-9_]+\s*,|"
    r"\.word|\.long)\s*([A-Za-z_][A-Za-z0-9_]*)\b"
)
RE_BLOCK_COMMENT = re.compile(r"^\s*/\*\s*(.*?)\s*(?:\*/)?\s*$")
RE_LINE_COMMENT = re.compile(r"^\s*(?://|@)\s*(.+?)\s*$")


def _strip_comments(line: str, in_block: bool = False):
    """Strip /* ... */ and // comments while tracking multiline block comment state."""
    out = []
    i = 0
    n = len(line)
    while i < n:
        if in_block:
            end = line.find("*/", i)
            if end == -1:
                return "".join(out), True
            in_block = False
            i = end + 2
        else:
            if line[i : i + 2] == "/*":
                in_block = True
                i += 2
            elif line[i : i + 2] == "//":
                break
            else:
                out.append(line[i])
                i += 1
    return "".join(out), in_block


def _extract_calls(code_line: str):
    """Return list of called symbol names from a single (possibly ';'-joined) code line."""
    found = []
    for stmt in code_line.split(";"):
        m = RE_CALL.match(stmt)
        if m:
            found.append(m.group(1))
    return found


def _file_arch_subdir(path: Path):
    parts = path.relative_to(ROOT).parts
    if len(parts) > 2 and parts[0] == "arch":
        return parts[1], parts[2] if len(parts) > 3 else "other"
    if parts[0] == "boards":
        return "board", parts[1] if len(parts) > 2 else "boards"
    if parts[0] == "include":
        return "inc", "include"
    return "other", parts[0]


def scan_file(path: Path, include_local_funcs: bool = False):
    """Return list of symbol dicts defined in a single .S/.inc file."""
    lines = path.read_text(encoding="utf-8", errors="ignore").splitlines()
    total_lines = len(lines)
    rel = path.relative_to(ROOT).as_posix()
    arch, subdir = _file_arch_subdir(path)

    globals_order = []
    global_set = set()
    func_set = set()
    label_line = {}
    label_section = {}
    size_end = {}
    cur_section = ".text"

    for idx, line in enumerate(lines, 1):
        m_sec = RE_SECTION.match(line)
        if m_sec:
            cur_section = m_sec.group(1) or f".{m_sec.group(2)}"
        m_glob = RE_GLOB.match(line)
        if m_glob:
            sym = m_glob.group(1)
            if sym not in global_set:
                global_set.add(sym)
                globals_order.append((sym, idx))
        m_tf = RE_TYPE_FUNC.match(line)
        if m_tf:
            func_set.add(m_tf.group(1))
        m_lbl = RE_LABEL.match(line)
        if m_lbl:
            sym = m_lbl.group(1)
            if sym not in label_line:
                label_line[sym] = idx
                label_section[sym] = cur_section
        m_sz = RE_SIZE.match(line)
        if m_sz:
            size_end[m_sz.group(1)] = idx

    # Optionally include file-local functions (e.g. _comp_refresh_ui)
    syms_to_emit = list(globals_order)
    if include_local_funcs:
        seen = set(global_set)
        for sym, lno in label_line.items():
            if sym in seen:
                continue
            sec = label_section.get(sym, ".text")
            is_text = not any(k in sec for k in (".bss", ".data", ".rodata", ".mcrs"))
            if sym in func_set or (is_text and sym.startswith("_")):
                seen.add(sym)
                syms_to_emit.append((sym, lno))

    defined = []
    for sym, g_line in syms_to_emit:
        start = label_line.get(sym, g_line)
        sec = label_section.get(sym, ".text")
        is_data = any(k in sec for k in (".bss", ".data", ".rodata", ".mcrs")) or sym.startswith("g_")
        kind = "data" if (is_data and sym not in func_set) else "func"
        defined.append({
            "symbol": sym,
            "arch": arch,
            "subdir": subdir,
            "file": rel,
            "start": start,
            "decl": g_line,
            "size_end": size_end.get(sym),
            "kind": kind,
            "section": sec,
            "file_lines": total_lines,
            "is_global": sym in global_set,
        })

    defined.sort(key=lambda d: d["start"])
    for i, item in enumerate(defined):
        if item["size_end"] and item["size_end"] >= item["start"]:
            end = item["size_end"]
        elif item["kind"] == "data":
            nxt = defined[i + 1]["start"] - 1 if i + 1 < len(defined) else item["start"]
            end = min(nxt, item["start"] + 1)
        else:
            end = defined[i + 1]["start"] - 1 if i + 1 < len(defined) else total_lines
        item["end"] = max(item["start"], end)
        item["lines"] = item["end"] - item["start"] + 1
        item.pop("size_end", None)
        item.pop("decl", None)
    return defined


def scan_all(include_local_funcs: bool = False):
    entries = []
    file_stats = []
    for arch in ARCHES:
        base = ROOT / "arch" / arch
        if not base.exists():
            continue
        asm_paths = sorted(
            p for p in base.rglob("*")
            if p.is_file() and p.suffix in (".S", ".inc")
        )
        for p in asm_paths:
            rel = p.relative_to(ROOT).as_posix()
            n_lines = sum(1 for _ in p.open("r", encoding="utf-8", errors="ignore"))
            parts = p.relative_to(ROOT).parts
            sub_rel = "/".join(parts[3:]) if len(parts) > 3 else p.name
            file_stats.append({
                "arch": arch,
                "subdir": parts[2] if len(parts) > 3 else "other",
                "file": rel,
                "sub_rel": sub_rel,
                "lines": n_lines,
            })
            entries.extend(scan_file(p, include_local_funcs=include_local_funcs))
    return entries, file_stats


def _iter_asm_files(arch_filter=None, file_pat=None, include_boards=True, include_headers=False):
    paths = []
    for arch in ARCHES:
        if arch_filter and arch != arch_filter:
            continue
        base = ROOT / "arch" / arch
        if base.exists():
            paths.extend(sorted(p for p in base.rglob("*") if p.is_file() and p.suffix in (".S", ".inc")))
    if include_boards and not arch_filter:
        bdir = ROOT / "boards"
        if bdir.exists():
            paths.extend(sorted(p for p in bdir.rglob("*.S") if p.is_file()))
    if include_headers and not arch_filter:
        idir = ROOT / "include"
        if idir.exists():
            paths.extend(sorted(p for p in idir.rglob("*.inc") if p.is_file()))
    if file_pat:
        pat = file_pat.lower()
        paths = [p for p in paths if pat in p.relative_to(ROOT).as_posix().lower()]
    return paths


def _enclosing_symbol(syms_in_file, lineno: int) -> str:
    best = None
    for s in syms_in_file:
        if s["start"] <= lineno <= s["end"]:
            best = s["symbol"]
        elif s["start"] > lineno:
            break
    return best or "<top-level>"


def find_refs(pattern: str, arch_filter=None, file_pat=None):
    """Find all call / address / symbol references across arch/ and boards/."""
    rx_sym = re.compile(pattern, re.IGNORECASE)
    # Match exact symbol tokens on code lines (skip pure comments, labels, .globl/.type/.size)
    re_tok = re.compile(r"\b([A-Za-z_][A-Za-z0-9_]*)\b")
    results = []
    for p in _iter_asm_files(arch_filter=arch_filter, file_pat=file_pat, include_boards=True):
        text = p.read_text(encoding="utf-8", errors="ignore")
        if not rx_sym.search(text):
            continue
        lines = text.splitlines()
        syms = scan_file(p, include_local_funcs=True)
        rel = p.relative_to(ROOT).as_posix()
        arch, _ = _file_arch_subdir(p)
        in_block = False
        for idx, raw in enumerate(lines, 1):
            code, in_block = _strip_comments(raw, in_block)
            code = code.strip()
            if not code:
                continue
            if code.startswith((".globl", ".global", ".type", ".size", ".weak", ".section")):
                continue
            # Skip label definition itself (e.g. `mc_ui_btn_event:`)
            m_lbl = RE_LABEL.match(code)
            if m_lbl and rx_sym.fullmatch(m_lbl.group(1)):
                continue
            ref_kind = "ref"
            matched = None
            for stmt in code.split(";"):
                stmt = stmt.strip()
                m_ref = RE_ADDR_REF.match(stmt)
                if m_ref and rx_sym.search(m_ref.group(1)):
                    matched = m_ref.group(1)
                    if RE_CALL.match(stmt):
                        ref_kind = "call"
                    elif stmt.startswith((".word", ".long")):
                        ref_kind = "ptr"
                    else:
                        ref_kind = "addr"
                    break
            if not matched:
                for m in re_tok.finditer(code):
                    tok = m.group(1)
                    if rx_sym.search(tok):
                        matched = tok
                        break
            if not matched:
                continue
            results.append({
                "arch": arch,
                "file": rel,
                "line": idx,
                "in_func": _enclosing_symbol(syms, idx),
                "kind": ref_kind,
                "symbol": matched,
                "code": raw.strip(),
            })
    return results


def build_outline(pattern: str, arch_filter=None, file_pat=None):
    """Build a compact structural outline (header, sections, labels, calls) of matching functions."""
    rx = re.compile(pattern, re.IGNORECASE)
    entries, _ = scan_all(include_local_funcs=True)
    # Also scan board_init in boards/
    bdir = ROOT / "boards"
    if bdir.exists() and not arch_filter:
        for bp in sorted(bdir.rglob("board.S")):
            entries.extend(scan_file(bp, include_local_funcs=True))

    matches = [e for e in entries if e["kind"] == "func" and rx.search(e["symbol"])]
    if arch_filter:
        matches = [e for e in matches if e["arch"] == arch_filter]
    if file_pat:
        fp = file_pat.lower()
        matches = [e for e in matches if fp in e["file"].lower()]

    outlines = []
    for e in matches:
        p = ROOT / e["file"]
        lines = p.read_text(encoding="utf-8", errors="ignore").splitlines()
        start, end = e["start"], e["end"]

        # Capture leading doc comment immediately before the symbol (up to 6 lines)
        header_comments = []
        scan_up = max(1, start - 8)
        for lno in range(start - 1, scan_up - 1, -1):
            s = lines[lno - 1].strip()
            if not s or s.startswith((".globl", ".global", ".type", ".thumb_func", ".align", ".balign", ".section")):
                continue
            if s.startswith(("/*", "*", "//")):
                header_comments.append((lno, s))
            else:
                break
        header_comments.reverse()

        items = []
        seen_calls_in_block = set()
        for lno in range(start, min(end, len(lines)) + 1):
            raw = lines[lno - 1]
            stripped = raw.strip()
            if not stripped:
                continue
            # Section/block comment on its own line
            m_bc = RE_BLOCK_COMMENT.match(raw)
            if m_bc:
                txt = m_bc.group(1).strip("=*- \t")
                if txt and len(txt) >= 4:
                    items.append({"line": lno, "kind": "note", "text": txt})
                    seen_calls_in_block.clear()
                continue
            m_lc = RE_LINE_COMMENT.match(raw)
            if m_lc:
                txt = m_lc.group(1).strip("=*- \t")
                if txt and len(txt) >= 4:
                    items.append({"line": lno, "kind": "note", "text": txt})
                    seen_calls_in_block.clear()
                continue
            # Local label
            m_ll = RE_LOCAL_LABEL.match(raw)
            if m_ll:
                items.append({"line": lno, "kind": "label", "text": m_ll.group(1)})
                seen_calls_in_block.clear()
            # Outgoing call(s)
            code, _ = _strip_comments(raw, False)
            for callee in _extract_calls(code):
                if callee not in seen_calls_in_block:
                    items.append({"line": lno, "kind": "call", "text": callee})
                    seen_calls_in_block.add(callee)

        outlines.append({
            "symbol": e["symbol"],
            "arch": e["arch"],
            "file": e["file"],
            "start": start,
            "end": end,
            "lines": e["lines"],
            "header": [t for _, t in header_comments],
            "items": items,
        })
    return outlines


def find_consts(pattern: str, arch_filter=None, file_pat=None):
    """Search .equ / .set / #define constants across include/ and arch/."""
    rx = re.compile(pattern, re.IGNORECASE)
    results = []
    paths = _iter_asm_files(
        arch_filter=arch_filter,
        file_pat=file_pat,
        include_boards=True,
        include_headers=True,
    )
    for p in paths:
        rel = p.relative_to(ROOT).as_posix()
        arch, _ = _file_arch_subdir(p)
        for idx, line in enumerate(p.read_text(encoding="utf-8", errors="ignore").splitlines(), 1):
            m = RE_EQU.match(line)
            if not m:
                continue
            name = m.group(1) or m.group(3)
            val = (m.group(2) or m.group(4)).strip()
            if not rx.search(name) and not rx.search(line):
                continue
            cm = RE_INLINE_COMMENT.search(line)
            comment = (cm.group(1) or cm.group(2)).strip() if cm else ""
            results.append({
                "name": name,
                "value": val,
                "arch": arch,
                "file": rel,
                "line": idx,
                "comment": comment,
            })
    return results


def parse_boards(board_filter: str = "all"):
    """Parse all boards/*/board.S files for instant hardware/pinout lookup."""
    bdir = ROOT / "boards"
    boards = []
    for bp in sorted(bdir.glob("*/board.S")):
        name = bp.parent.name
        if board_filter != "all" and board_filter.lower() not in name.lower():
            continue
        lines = bp.read_text(encoding="utf-8", errors="ignore").splitlines()
        text = "\n".join(lines)
        if ".thumb" in text:
            arch, mcu = "arm", "nRF52840"
        elif "entry   sp" in text or "entry\tsp" in text:
            arch = "xtensa"
            mcu = "ESP32" if ("LX6" in text and "ESP32-S3" not in text) else "ESP32-S3"
        else:
            arch, mcu = "rv32", "ESP32-C6"

        header_lines = []
        for l in lines[:12]:
            s = l.strip()
            if s.startswith(("/*", "*")):
                cleaned = s.lstrip("/* ").rstrip("*/ ").strip()
                if cleaned and not set(cleaned) <= {"=", "-"}:
                    header_lines.append(cleaned)

        fields = []
        in_cfg = False
        cfg_sym = None
        cfg_start = 0
        init_start = 0
        init_calls = []
        for idx, line in enumerate(lines, 1):
            m_lbl = RE_LABEL.match(line)
            if m_lbl:
                lbl = m_lbl.group(1)
                if lbl in ("board_config", "g_board_cfg", "g_board_desc", "board_pinout_info"):
                    in_cfg = True
                    cfg_sym = lbl
                    cfg_start = idx
                    continue
                elif lbl == "board_init":
                    in_cfg = False
                    init_start = idx
                    continue
                elif in_cfg:
                    in_cfg = False
            if in_cfg:
                s = line.strip()
                if s.startswith((".byte", ".hword", ".word", ".long")):
                    parts = s.split(None, 1)
                    directive = parts[0]
                    rest = parts[1] if len(parts) > 1 else ""
                    cm = RE_INLINE_COMMENT.search(rest)
                    comment = (cm.group(1) or cm.group(2)).strip() if cm else ""
                    val, _ = _strip_comments(rest, False)
                    fields.append({"line": idx, "dir": directive, "value": val.strip(), "comment": comment})
            elif init_start:
                code, _ = _strip_comments(line, False)
                for callee in _extract_calls(code):
                    init_calls.append((idx, callee))

        def _compact_btn():
            for f in fields:
                c = f["comment"].lower()
                if "btn_pin" in c or "pin_btn" in c:
                    m_pin = re.search(r"(P\d\.\d+|GPIO\d+)", f["comment"])
                    return m_pin.group(1) if m_pin else f["value"]
            for h in header_lines:
                m_b = re.search(r"(?:BOOT|BtnB)\s*=\s*(GPIO\d+)", h)
                if m_b:
                    return m_b.group(1)
            return "—"

        def _compact_disp():
            for f in fields:
                c = f["comment"].lower()
                if "disp_type" in c or "display_type" in c:
                    return re.sub(r"^\+\d+\s+\w+\s*[:=]\s*", "", f["comment"]).strip()
            for h in header_lines:
                if any(k in h for k in ("OLED", "ILI9342", "E-Paper", "ST77", "SSD1")):
                    return h[:34]
            for h in header_lines:
                if "TFT" in h:
                    return h[:34]
            return "none (headless)"

        boards.append({
            "board": name,
            "arch": arch,
            "mcu": mcu,
            "file": bp.relative_to(ROOT).as_posix(),
            "cfg_symbol": cfg_sym or "—",
            "cfg_line": cfg_start,
            "init_line": init_start,
            "header": header_lines,
            "fields": fields,
            "init_calls": init_calls,
            "summary": {
                "display": _compact_disp(),
                "btn": _compact_btn(),
            },
        })
    return boards


def render_markdown(entries, file_stats) -> str:
    lines = [
        "# ommesh-fw — Cross-ISA Symbol Map",
        "",
        "> Auto-generated by `python tools/symbol_index.py --write-doc`. Do not edit manually.",
        "> For instant CLI lookup: `python tools/symbol_index.py <pattern>` "
        "(`--refs`, `--outline`, `--board`, `--const`).",
        "",
        "## Module File Layout (lines per ISA)",
        "",
    ]

    by_mod = defaultdict(dict)
    for fs in file_stats:
        by_mod[(fs["subdir"], fs["sub_rel"])][fs["arch"]] = fs["lines"]

    lines.append("| Subsystem | File | ARM | RV32 | Xtensa |")
    lines.append("|---|---|---:|---:|---:|")
    for sub in SUBDIR_ORDER:
        fnames = sorted(fn for (s, fn) in by_mod if s == sub)
        for fn in fnames:
            d = by_mod[(sub, fn)]
            a = str(d["arm"]) if "arm" in d else "—"
            r = str(d["rv32"]) if "rv32" in d else "—"
            x = str(d["xtensa"]) if "xtensa" in d else "—"
            lines.append(f"| `{sub}` | `{fn}` | {a} | {r} | {x} |")

    lines.append("")
    lines.append("## Global Symbols by Subsystem")
    lines.append("")

    by_sub_sym = defaultdict(lambda: defaultdict(list))
    for e in entries:
        by_sub_sym[e["subdir"]][e["symbol"]].append(e)

    def fmt_loc(items):
        if not items:
            return "—"
        it = items[0]
        parts = Path(it["file"]).parts
        fname = "/".join(parts[3:]) if len(parts) > 3 else Path(it["file"]).name
        if it["kind"] == "data" and it["lines"] <= 3:
            return f"`{fname}:L{it['start']}`"
        return f"`{fname}:L{it['start']}-L{it['end']}` ({it['lines']}L)"

    for sub in SUBDIR_ORDER:
        syms = by_sub_sym.get(sub)
        if not syms:
            continue
        lines.append(f"### `{sub}/`")
        lines.append("")
        lines.append("| Symbol | Kind | ARM | RV32 | Xtensa |")
        lines.append("|---|---|---|---|---|")
        for sym in sorted(syms.keys()):
            per_arch = defaultdict(list)
            kind = "func"
            for it in syms[sym]:
                per_arch[it["arch"]].append(it)
                kind = it["kind"]
            lines.append(
                f"| `{sym}` | {kind} | {fmt_loc(per_arch['arm'])} | "
                f"{fmt_loc(per_arch['rv32'])} | {fmt_loc(per_arch['xtensa'])} |"
            )
        lines.append("")

    return "\n".join(lines).rstrip() + "\n"


def main():
    ap = argparse.ArgumentParser(description="Cross-ISA assembly symbol index, call-graph & board lookup")
    ap.add_argument("query", nargs="?", help="Substring or regex to match symbol names")
    ap.add_argument("--arch", choices=ARCHES, help="Restrict results to one ISA")
    ap.add_argument("--file", dest="file_pat", help="Filter by filename substring")
    ap.add_argument("--largest", type=int, metavar="N", help="Show top N largest functions across all ISAs")
    ap.add_argument("--refs", metavar="PATTERN", help="Find all call/address references to matching symbol(s)")
    ap.add_argument("--outline", metavar="PATTERN", help="Show section comments, labels & calls inside matching function(s)")
    ap.add_argument("--board", metavar="NAME", help="Inspect board config/pinout ('all' or board name substring)")
    ap.add_argument("--const", dest="const_pat", metavar="PATTERN", help="Search .equ/.set/#define constants across include/ and arch/")
    ap.add_argument("--write-doc", action="store_true", help="Regenerate docs/SYMBOL_MAP.md")
    ap.add_argument("--json", action="store_true", help="Emit machine-readable JSON")
    args = ap.parse_args()

    # Mode 1: --refs
    if args.refs:
        refs = find_refs(args.refs, arch_filter=args.arch, file_pat=args.file_pat)
        if args.json:
            print(json.dumps(refs, indent=2))
            return
        if not refs:
            print("No references found.")
            return
        print(f"{'Arch':<6} {'Kind':<4} {'In Function':<28} {'Location':<44} Code")
        print("-" * 116)
        for r in refs:
            loc = f"{r['file']}:L{r['line']}"
            print(f"{r['arch']:<6} {r['kind']:<4} {r['in_func']:<28} {loc:<44} {r['code']}")
        print(f"\nTotal: {len(refs)} reference(s)")
        return

    # Mode 2: --outline
    if args.outline:
        outlines = build_outline(args.outline, arch_filter=args.arch, file_pat=args.file_pat)
        if args.json:
            print(json.dumps(outlines, indent=2))
            return
        if not outlines:
            print("No matching functions found.")
            return
        for o in outlines:
            print(f"=== {o['symbol']} [{o['arch']}] {o['file']}:L{o['start']}-L{o['end']} ({o['lines']}L) ===")
            for h in o["header"][:4]:
                print(f"  {h}")
            for it in o["items"]:
                tag = {"note": "#", "label": ":", "call": "->"}[it["kind"]]
                print(f"  L{it['line']:<5} {tag:<2} {it['text']}")
            print()
        return

    # Mode 3: --board
    if args.board:
        boards = parse_boards(args.board)
        if args.json:
            print(json.dumps(boards, indent=2))
            return
        if not boards:
            print("No matching boards found.")
            return
        if args.board == "all" or len(boards) > 1:
            print(f"{'Board':<13} {'Arch':<6} {'MCU':<9} {'BTN':<7} {'Display':<34} File")
            print("-" * 102)
            for b in boards:
                disp = b["summary"]["display"][:33]
                print(f"{b['board']:<13} {b['arch']:<6} {b['mcu']:<9} {b['summary']['btn']:<7} {disp:<34} {b['file']}")
            return
        b = boards[0]
        print(f"=== {b['board']} ({b['arch']} / {b['mcu']}) — {b['file']} ===")
        for h in b["header"]:
            print(f"  {h}")
        print(f"\nConfig struct `{b['cfg_symbol']}` (L{b['cfg_line']}):")
        for f in b["fields"]:
            print(f"  L{f['line']:<4} {f['dir']:<7} {f['value']:<20} /* {f['comment']} */")
        print(f"\nboard_init (L{b['init_line']}) calls:")
        for lno, callee in b["init_calls"]:
            print(f"  L{lno:<4} -> {callee}")
        return

    # Mode 4: --const
    if args.const_pat:
        consts = find_consts(args.const_pat, arch_filter=args.arch, file_pat=args.file_pat)
        if args.json:
            print(json.dumps(consts, indent=2))
            return
        if not consts:
            print("No matching constants found.")
            return
        print(f"{'Constant':<30} {'Value':<14} {'Arch':<6} {'Location':<40} Comment")
        print("-" * 116)
        for c in consts:
            loc = f"{c['file']}:L{c['line']}"
            print(f"{c['name']:<30} {c['value']:<14} {c['arch']:<6} {loc:<40} {c['comment']}")
        print(f"\nTotal: {len(consts)} constant(s)")
        return

    entries, file_stats = scan_all()

    if args.write_doc:
        out_path = ROOT / "docs" / "SYMBOL_MAP.md"
        out_path.write_text(render_markdown(entries, file_stats), encoding="utf-8")
        print(f"[OK] Wrote {out_path.relative_to(ROOT).as_posix()} ({len(entries)} symbols across {len(file_stats)} .S/.inc files)")
        return

    filtered = entries
    if args.arch:
        filtered = [e for e in filtered if e["arch"] == args.arch]
    if args.file_pat:
        pat = args.file_pat.lower()
        filtered = [e for e in filtered if pat in e["file"].lower()]
    if args.query:
        rx = re.compile(args.query, re.IGNORECASE)
        filtered = [e for e in filtered if rx.search(e["symbol"])]

    if args.largest:
        filtered = sorted((e for e in filtered if e["kind"] == "func"), key=lambda e: -e["lines"])[: args.largest]
    else:
        filtered = sorted(filtered, key=lambda e: (e["symbol"], ARCHES.index(e["arch"]) if e["arch"] in ARCHES else 9))

    if args.json:
        print(json.dumps(filtered, indent=2))
        return

    if not filtered:
        print("No matching symbols found.")
        return

    print(f"{'Symbol':<36} {'Arch':<6} {'Kind':<4} {'Lines':>5}  Location")
    print("-" * 96)
    for e in filtered:
        print(
            f"{e['symbol']:<36} {e['arch']:<6} {e['kind']:<4} {e['lines']:>5}  "
            f"{e['file']}:L{e['start']}-L{e['end']}"
        )


if __name__ == "__main__":
    main()
