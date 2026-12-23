#!/usr/bin/env python3
"""Run cppcheck with the MISRA C:2012 addon and write a Markdown report.

Tier A (gated): application modules written for this project. Every finding
must be fixed or covered by tools/misra_deviations.txt, otherwise the script
exits with status 1.
Tier B (informational): CubeMX-generated files and the original drivers.
Their findings are listed in the report but do not fail the check.

Usage: tools/misra_check.py [report.md]
Optional: MISRA_RULE_TEXTS=/path/to/rules.txt for rule headlines (the MISRA
rule texts are copyrighted and not part of this repository).
"""
import fnmatch
import os
import subprocess
import sys
import xml.etree.ElementTree as ET
from collections import Counter, defaultdict

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))

TIER_A_SOURCES = [
    "Core/Src/crc8.c",
    "Core/Src/can_protocol.c",
    "Core/Src/task_monitor.c",
    "Core/Src/safety.c",
    "Core/Src/timing_stats.c",
    "Core/Src/fault_injection.c",
    "Core/Src/node_messages.c",
    "Core/Src/app_tasks.c",
]
TIER_A_HEADERS = [
    "Core/Inc/crc8.h",
    "Core/Inc/can_protocol.h",
    "Core/Inc/task_monitor.h",
    "Core/Inc/safety.h",
    "Core/Inc/timing_stats.h",
    "Core/Inc/fault_injection.h",
    "Core/Inc/node_messages.h",
    "Core/Inc/app_config.h",
    "Core/Inc/app_tasks.h",
    "Core/Inc/app_handles.h",
]
# Analysed together with tier A so that cross-file rules (2.5, 8.7, ...) see
# every use, but reported for information only.
TIER_B_SOURCES = [
    "Core/Src/main.c",
    "Core/Src/freertos.c",
    "Core/Src/mcp2515.c",
    "Core/Src/mpu6050.c",
    "Core/Src/vl53l0x.c",
]

INCLUDES = [
    "Core/Inc",
    "Drivers/STM32F4xx_HAL_Driver/Inc",
    "Drivers/CMSIS/Device/ST/STM32F4xx/Include",
    "Drivers/CMSIS/Include",
    "Middlewares/Third_Party/FreeRTOS/Source/include",
    "Middlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS",
    "Middlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F",
]
DEFINES = ["STM32F411xE", "USE_HAL_DRIVER", "DEBUG", "__GNUC__", "__ARM_ARCH_7EM__"]


def load_deviations(path):
    devs = []
    with open(path) as f:
        for line in f:
            line = line.split("#", 1)[0].strip()
            if line:
                rule, glob, dev_id = line.split()
                devs.append((rule, glob, dev_id))
    return devs


def run_cppcheck():
    addon = "misra"
    rule_texts = os.environ.get("MISRA_RULE_TEXTS")
    if rule_texts:
        addon_cfg = os.path.join(ROOT, "build", "misra_addon.json")
        os.makedirs(os.path.dirname(addon_cfg), exist_ok=True)
        with open(addon_cfg, "w") as f:
            f.write('{"script": "misra.py", "args": ["--rule-texts=%s"]}' % rule_texts)
        addon = addon_cfg

    cmd = ["cppcheck", "--addon=" + addon, "--std=c11", "--xml", "--xml-version=2",
           "--enable=style,warning,portability,performance", "--inline-suppr",
           "--platform=arm32-wchar_t4", "--suppress=missingIncludeSystem",
           "--suppress=*:*/Drivers/*", "--suppress=*:*/Middlewares/*", "-q"]
    cmd += ["-D" + d for d in DEFINES]
    cmd += ["-I" + os.path.join(ROOT, i) for i in INCLUDES]
    cmd += [os.path.join(ROOT, s) for s in TIER_A_SOURCES + TIER_B_SOURCES]

    proc = subprocess.run(cmd, capture_output=True, text=True, cwd=ROOT)
    version = subprocess.run(["cppcheck", "--version"], capture_output=True,
                             text=True).stdout.strip()
    return proc.stderr, version


def parse(xml_text):
    findings = []
    root = ET.fromstring(xml_text)
    for err in root.iter("error"):
        loc = err.find("location")
        if loc is None:
            continue
        path = os.path.relpath(os.path.abspath(os.path.join(ROOT, loc.get("file"))), ROOT)
        if path.startswith(("Drivers/", "Middlewares/")):
            continue
        findings.append({
            "rule": err.get("id"),
            "file": path,
            "line": int(loc.get("line", "0")),
            "msg": err.get("msg", ""),
        })
    return findings


def main():
    report_path = sys.argv[1] if len(sys.argv) > 1 else os.path.join(
        ROOT, "build", "misra", "misra_report.md")
    devs = load_deviations(os.path.join(ROOT, "tools", "misra_deviations.txt"))
    xml_text, version = run_cppcheck()
    findings = parse(xml_text)

    tier_a_files = set(TIER_A_SOURCES + TIER_A_HEADERS)
    unapproved, deviated, informational = [], defaultdict(list), []
    for f in findings:
        if f["file"] in tier_a_files:
            dev = next((d for r, g, d in devs
                        if r == f["rule"] and fnmatch.fnmatch(f["file"], g)), None)
            if dev:
                deviated[dev].append(f)
            else:
                unapproved.append(f)
        else:
            informational.append(f)

    out = []
    out.append("# MISRA C:2012 check report\n")
    out.append(f"Tool: {version} with the MISRA addon (`tools/misra_check.py`).\n")
    out.append("| Scope | Files | Open findings | Covered by deviations |")
    out.append("| --- | --- | --- | --- |")
    out.append(f"| Tier A (gated) | {len(TIER_A_SOURCES)} sources, {len(TIER_A_HEADERS)} headers "
               f"| {len(unapproved)} | {sum(len(v) for v in deviated.values())} |")
    out.append(f"| Tier B (informational) | {len(TIER_B_SOURCES)} sources + CubeMX headers "
               f"| {len(informational)} | - |\n")

    out.append("## Tier A: open findings\n")
    if unapproved:
        for f in sorted(unapproved, key=lambda x: (x["file"], x["line"])):
            out.append(f"- `{f['file']}:{f['line']}` {f['rule']}: {f['msg']}")
    else:
        out.append("None.")
    out.append("")

    out.append("## Tier A: findings covered by deviations\n")
    if deviated:
        out.append("| Deviation | Rule | File | Count |")
        out.append("| --- | --- | --- | --- |")
        for dev in sorted(deviated):
            for (rule, path), n in sorted(Counter((f["rule"], f["file"])
                                                  for f in deviated[dev]).items()):
                out.append(f"| {dev} | {rule} | `{path}` | {n} |")
    else:
        out.append("None.")
    out.append("")

    out.append("## Tier B: informational findings by file and rule\n")
    if informational:
        out.append("| File | Rule | Count |")
        out.append("| --- | --- | --- |")
        for (path, rule), n in sorted(Counter((f["file"], f["rule"])
                                              for f in informational).items()):
            out.append(f"| `{path}` | {rule} | {n} |")
    else:
        out.append("None.")
    out.append("")

    os.makedirs(os.path.dirname(os.path.abspath(report_path)), exist_ok=True)
    with open(report_path, "w") as f:
        f.write("\n".join(out))

    print(f"{version}: tier A open={len(unapproved)} "
          f"deviated={sum(len(v) for v in deviated.values())}, "
          f"tier B informational={len(informational)}")
    for f in unapproved:
        print(f"  OPEN {f['file']}:{f['line']} {f['rule']} {f['msg']}")
    print(f"Report: {report_path}")
    return 1 if unapproved else 0


if __name__ == "__main__":
    sys.exit(main())
