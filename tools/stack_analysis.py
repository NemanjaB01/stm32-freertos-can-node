#!/usr/bin/env python3
"""Static worst-case stack usage per FreeRTOS task.

Reads the call graph GCC writes with -fcallgraph-info=su (one .ci file per
object, see tools/build_firmware.sh), finds the deepest path from each task
entry function and compares it with the stack the task is created with.

Functions without a .ci file (precompiled newlib: snprintf, memcpy, ...)
are taken from the disassembly of the linked ELF instead: frame size from
the prologue (push/stmdb/vpush/sub sp) and callees from bl/tail-call b.

Limits (also listed in the report):
  * calls through function pointers are not followed;
  * recursion is reported, not unrolled.
The measured high-water marks (UART diagnostics report) cover what static
analysis cannot see; docs/timing-and-stack.md compares both.

Usage: tools/stack_analysis.py [firmware-build-dir] [report.md]
"""
import glob
import os
import re
import shutil
import subprocess
import sys

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))

# entry function (callgraph title suffix), task name, where its stack size is
# defined: ("define", NAME) in app_tasks.c or ("thread", name) in main.c.
TASKS = [
    ("StartDefaultTask", "sensorTask", ("thread", "sensorTask")),
    ("StartCommTask", "commTask", ("thread", "commTask")),
    ("app_tasks.c:CanRxTask", "canrx", ("define", "CANRX_STACK_WORDS")),
    ("app_tasks.c:DiagTask", "diag", ("define", "DIAG_STACK_WORDS")),
    ("app_tasks.c:WdgTask", "wdg", ("define", "WDG_STACK_WORDS")),
]


def stack_words(kind, name):
    """Stack depth in words, read from the source so it cannot drift."""
    if kind == "define":
        with open(os.path.join(ROOT, "Core", "Src", "app_tasks.c")) as f:
            m = re.search(rf"#define\s+{name}\s+\((\d+)U?\)", f.read())
    else:
        with open(os.path.join(ROOT, "Core", "Src", "main.c")) as f:
            m = re.search(rf"osThreadDef\({name},[^;]*,\s*(\d+)\);", f.read())
    if not m:
        raise SystemExit(f"stack size for {name} not found")
    return int(m.group(1))

# Cortex-M4F context saved on the task stack at a switch, worst case with an
# active FPU context: hardware frame 26 words + r4-r11, s16-s31, EXC_RETURN 17.
CONTEXT_BYTES = (26 + 17) * 4

# GCC turns these calls into newlib's integer-only variants.
LIB_ALIASES = {"snprintf": "sniprintf", "sprintf": "siprintf", "printf": "iprintf",
               "vsnprintf": "vsniprintf"}

NODE_RE = re.compile(r'node: \{ title: "([^"]+)" label: "([^"]*)"')
EDGE_RE = re.compile(r'edge: \{ sourcename: "([^"]+)" targetname: "([^"]+)"')
SIZE_RE = re.compile(r'\\n(\d+) bytes \(([^)]+)\)')


def load(build_dir):
    frames, quals, edges = {}, {}, {}
    for path in glob.glob(os.path.join(build_dir, "**", "*.ci"), recursive=True):
        with open(path, errors="replace") as f:
            for line in f:
                m = NODE_RE.search(line)
                if m:
                    size = SIZE_RE.search(m.group(2))
                    if size:
                        frames[m.group(1)] = int(size.group(1))
                        quals[m.group(1)] = size.group(2)
                    continue
                m = EDGE_RE.search(line)
                if m:
                    edges.setdefault(m.group(1), set()).add(m.group(2))
    return frames, quals, edges


def load_elf(elf):
    """name -> (frame bytes, callees, has indirect call) from objdump -d."""
    objdump = os.environ.get("ARM_GCC_PREFIX", "arm-none-eabi-") + "objdump"
    if not os.path.exists(elf) or shutil.which(objdump) is None:
        return {}
    text = subprocess.run([objdump, "-d", "--no-show-raw-insn", elf],
                          capture_output=True, text=True).stdout
    funcs, cur, n_insn = {}, None, 0
    head_re = re.compile(r"^[0-9a-f]+ <([^>]+)>:$")
    insn_re = re.compile(r"^\s*[0-9a-f]+:\s+(\S+)\s*(.*)$")
    for line in text.splitlines():
        m = head_re.match(line)
        if m:
            cur, n_insn = m.group(1), 0
            funcs[cur] = [0, set(), False]
            continue
        m = insn_re.match(line)
        if not m or cur is None:
            continue
        op, args = m.group(1), m.group(2)
        n_insn += 1
        if n_insn <= 12:   # prologue only
            regs = re.search(r"\{([^}]*)\}", args)
            if op in ("push", "push.w") or (op.startswith("stmdb") and args.startswith("sp!")):
                funcs[cur][0] += 4 * count_regs(regs.group(1)) if regs else 0
            elif op.startswith("vpush"):
                funcs[cur][0] += (8 if "d" in args else 4) * count_regs(regs.group(1)) if regs else 0
            elif op in ("sub", "sub.w", "subw") and args.startswith("sp,"):
                imm = re.search(r"#(\d+)", args)
                funcs[cur][0] += int(imm.group(1)) if imm else 0
        target = re.search(r"<([^>+]+)>", args)
        if op in ("bl", "blx") and target:
            funcs[cur][1].add(target.group(1))
        elif op.startswith("blx"):
            funcs[cur][2] = True
        elif op in ("b", "b.w") and target and target.group(1) != cur:
            funcs[cur][1].add(target.group(1))   # tail call
    return funcs


def count_regs(reglist):
    n = 0
    for part in reglist.split(","):
        part = part.strip()
        if "-" in part:
            lo, hi = part.split("-")
            n += int(re.sub(r"\D", "", hi)) - int(re.sub(r"\D", "", lo)) + 1
        elif part:
            n += 1
    return n


def worst_path(root, frames, quals, edges, by_name, elf):
    unresolved, flags, from_elf = set(), set(), set()
    memo = {}

    def visit_elf(name, stack):
        if name in stack:
            flags.add("recursion via " + name)
            return 0, []
        if name not in elf:
            unresolved.add(name)
            return 0, [name]
        if ("elf", name) in memo:
            return memo[("elf", name)]
        from_elf.add(name)
        frame, callees, indirect = elf[name]
        if indirect:
            flags.add("indirect call in " + name)
        best, best_path = 0, []
        for callee in sorted(callees):
            depth, path = visit_elf(callee, stack | {name})
            if depth > best:
                best, best_path = depth, path
        memo[("elf", name)] = (frame + best, [name] + best_path)
        return memo[("elf", name)]

    def visit(fn, stack):
        if fn in stack:
            flags.add("recursion via " + short(fn))
            return 0, []
        if fn in memo:
            return memo[fn]
        if fn not in frames and fn in by_name:
            fn = by_name[fn]   # weak/defined-with-path title
        if fn not in frames:
            if fn.startswith("__indirect_call"):
                flags.add("indirect call")
                return 0, [fn]
            name = short(fn).split(":")[-1]
            return visit_elf(LIB_ALIASES.get(name, name), frozenset())
        if "dynamic" in quals[fn] and "bounded" not in quals[fn]:
            flags.add("unbounded dynamic frame in " + short(fn))
        best, best_path = 0, []
        for callee in sorted(edges.get(fn, ())):
            depth, path = visit(callee, stack | {fn})
            if depth > best:
                best, best_path = depth, path
        memo[fn] = (frames[fn] + best, [fn] + best_path)
        return memo[fn]

    depth, path = visit(root, frozenset())
    return depth, path, unresolved, flags, from_elf


def short(title):
    return title.rsplit("/", 1)[-1]


def resolve_root(suffix, frames):
    matches = [t for t in frames if t == suffix or t.endswith("/" + suffix)]
    return matches[0] if matches else None


def main():
    build_dir = sys.argv[1] if len(sys.argv) > 1 else os.path.join(ROOT, "build", "firmware")
    report = sys.argv[2] if len(sys.argv) > 2 else os.path.join(build_dir, "stack_report.md")
    frames, quals, edges = load(build_dir)
    if not frames:
        print(f"No .ci files under {build_dir}; run tools/build_firmware.sh first")
        return 2
    # Unique "file.c:name" titles (weak functions) reachable by plain name.
    by_name, seen = {}, {}
    for title in frames:
        if ":" in title:
            name = title.rsplit(":", 1)[-1]
            seen[name] = seen.get(name, 0) + 1
            by_name[name] = title
    by_name = {n: t for n, t in by_name.items() if seen[n] == 1 and n not in frames}
    elf = load_elf(os.path.join(build_dir, "DataLogger.elf"))

    out = ["# Static stack analysis\n",
           f"Context-switch frame added to every task: {CONTEXT_BYTES} bytes.\n",
           "| Task | Allocated [B] | Static worst case [B] | Margin [B] | Deepest path |",
           "| --- | --- | --- | --- | --- |"]
    notes, failed = [], False
    for suffix, name, where in TASKS:
        words = stack_words(*where)
        root = resolve_root(suffix, frames)
        if root is None:
            out.append(f"| {name} | {words * 4} | entry `{suffix}` not found | | |")
            failed = True
            continue
        depth, path, unresolved, flags, from_elf = worst_path(root, frames, quals, edges,
                                                             by_name, elf)
        total = depth + CONTEXT_BYTES
        alloc = words * 4
        margin = alloc - total
        failed |= margin < 0
        chain = " > ".join(short(p).split(":")[-1] for p in path)
        out.append(f"| {name} | {alloc} | {total} | {margin} | {chain} |")
        if unresolved or flags or from_elf:
            notes.append(f"- **{name}**: from ELF disassembly: {', '.join(sorted(from_elf)) or '-'}"
                         f"; unresolved (0 bytes): {', '.join(sorted(unresolved)) or '-'}"
                         + (f"; {', '.join(sorted(flags))}" if flags else ""))
    out.append("")
    out.append("Functions without compiler call-graph data:\n")
    out.extend(notes or ["- none"])
    out.append("")

    os.makedirs(os.path.dirname(os.path.abspath(report)), exist_ok=True)
    with open(report, "w") as f:
        f.write("\n".join(out))
    print("\n".join(out))
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
