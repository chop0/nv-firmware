#!/usr/bin/env python3
"""The linker for the firmware (see config.toml): links with rust-lld, then prints a memory report and fails the
build if the max stack doesn't fit in the RAM the code leaves (the code runs from RAM). Cargo shows the report as a linker warning.

The stack figure comes from the disassembly: each function's frame from its pushes and `sub sp`, the call graph
from its branches. A call through a pointer is taken to reach the deepest function whose address is stored
anywhere, which over-estimates. ponytail: functions in a call cycle (core::fmt's helpers, through that
assumption) count once each; real recursion would need a depth given by hand.
"""
import collections, os, re, shutil, struct, subprocess, sys

EXCEPTION_FRAME = 8 + 32 + 72  # alignment, integer registers, lazily stacked FPU registers
BRANCHES = re.compile(r"b(l|x|lx|eq|ne|cs|cc|hs|lo|mi|pl|vs|vc|hi|ls|ge|lt|gt|le)?$|cbn?z$")
SP_IMMEDIATE = re.compile(r"sp,\s*(?:sp,\s*)?#(\d+)$")
KB = 1024


def main():
    host = re.search(r"host: (\S+)", run("rustc", "-vV"))[1]
    lld = f"{run('rustc', '--print', 'sysroot').strip()}/lib/rustlib/{host}/bin/rust-lld"
    status = subprocess.call([lld, "-flavor", "gnu", *sys.argv[1:]])
    if status:
        sys.exit(status)
    if "-o" not in sys.argv:
        return  # arguments came in a response file: linked, no report
    elf = sys.argv[sys.argv.index("-o") + 1]
    os.environ["PATH"] += ":/opt/homebrew/bin:/usr/local/bin"  # IDEs started from the Dock don't have these
    if not shutil.which("arm-none-eabi-objdump"):
        sys.exit(print("memory report skipped: arm-none-eabi-objdump isn't installed", file=sys.stderr))
    sys.exit(report(elf))


def run(*command):
    return subprocess.run(command, capture_output=True, text=True, check=True).stdout


def report(elf):
    symbols = [line.split(None, 3) for line in run("arm-none-eabi-nm", "-S", "-C", "--size-sort", elf).splitlines()]
    symbols = [(int(size, 16), name.strip()) for _, size, kind, name in symbols if kind in "tTrR"]
    where = {name: int(address, 16) for address, _, name in re.findall(r"^(\S+) (\S) (\S+)$", run("arm-none-eabi-nm", elf), re.M)}
    if "__ram_image_end" not in where:
        return 0  # not the firmware
    ram, image_end, stack_end, ram_end = (where[s] for s in ("__ram_vectors", "__ram_image_end", "_stack_end", "_stack_start"))
    total, image, statics = ram_end - ram, image_end - ram, stack_end - image_end

    functions = disassemble(elf)
    with open(elf, "rb") as file:
        raw = file.read()
    stored = [f for address, f in functions.items() if struct.pack("<I", address | 1) in raw]
    by_name = {f["name"]: f for f in functions.values()}
    handlers = [depth(f, stored, functions) for name, f in by_name.items() if re.fullmatch(r"\w+_IRQ\w*|HardFault_?|SysTick", name)]
    stack = depth(by_name["main"], stored, functions) + max(handlers, default=0) + EXCEPTION_FRAME
    spare = total - image - statics - stack

    profile = "release" if "/release/" in elf else "dev"
    out = [f"memory report ({profile} profile)", f"  RAM {total / KB:.0f} KB"]
    rows = [("code", image), ("statics", statics), ("max stack", stack), ("free", spare)]
    out += [f"    {label:<28}{size / KB:7.1f} KB {bar(size, total)}" for label, size in rows]
    largest = max(functions.values(), key=lambda f: f["frame"])
    out.append(f"    (largest frame: {largest['frame'] / KB:.1f} KB in {largest['name'][:60]})")

    groups = collections.Counter()
    for size, name in symbols:
        groups[group(name)] += size
    groups["strings, literals, padding"] = image - sum(groups.values())
    out.append("  code by module")
    out += [f"    {label:<28}{size / KB:7.1f} KB {bar(size, image)}" for label, size in groups.most_common(12)]
    out.append("  largest symbols")
    out += [f"    {size / KB:7.1f} KB  {name[:90]}" for size, name in symbols[:-7:-1]]
    if spare < 0:
        out.append(f"error: max stack overruns RAM by {-spare} bytes")
    print("\n".join(out), file=sys.stderr)
    return spare < 0


def bar(size, whole):
    return "#" * max(0, round(40 * size / whole))


def group(name):
    """Who a symbol belongs to: the firmware module, or the crate."""
    path = re.findall(r"[A-Za-z_]\w*(?=::)|[A-Za-z_]\w*$", re.sub(r"<.*? as |[<&]|\b(mut|dyn|impl) ", "", name))
    crate = path[0] if path else name
    if crate == "nv_firmware":
        module = "::".join(path[1:3] if path[1:2] == ["apps"] else path[1:2])
        return "main and inlined apps" if module.startswith("__cortex_m_rt") else module
    return {"usb_device": "usb", "usbd_serial": "usb", "usbd_storage": "usb"}.get(crate, crate)


def registers(operands):
    """How many registers `{r4, r5, r7-r9, lr}` lists."""
    count = 0
    for part in operands.strip("{} ").split(","):
        span = re.match(r"\s*[a-z]+(\d+)-[a-z]+(\d+)", part)
        count += int(span[2]) - int(span[1]) + 1 if span else 1
    return count


def disassemble(elf):
    """address -> {name, frame, calls: [(address, stack in use at the call)], indirect: stack at its deepest pointer call}"""
    functions, f = {}, None
    for line in run("arm-none-eabi-objdump", "-d", "-C", "--no-show-raw-insn", elf).splitlines():
        if start := re.match(r"([0-9a-f]{8}) <(.+)>:$", line):
            f = functions[int(start[1], 16)] = {"name": start[2], "frame": 0, "calls": [], "indirect": None, "now": 0}
            continue
        instruction = re.match(r"\s*[0-9a-f]+:\s+(\S+)\s*(.*)$", line)
        if not instruction or f is None:
            continue
        op, operands = instruction[1].split(".")[0], re.split(r"[;@]", instruction[2])[0].strip()
        immediate = SP_IMMEDIATE.match(operands)
        if op in ("push", "vpush"):
            f["now"] += (4 if op == "push" else 8) * registers(operands)
        elif op in ("pop", "vpop"):
            f["now"] -= (4 if op == "pop" else 8) * registers(operands)
        elif op in ("sub", "subw") and immediate:
            f["now"] += int(immediate[1])
        elif op in ("add", "addw") and immediate:
            f["now"] -= int(immediate[1])
        elif op == "str" and operands.endswith("[sp, #-4]!"):
            f["now"] += 4
        elif op == "ldr" and operands.endswith("[sp], #4"):
            f["now"] -= 4
        elif op.startswith("sub") and operands.startswith("sp"):
            sys.exit(f"memory report: {f['name']} sizes its frame at run time; give it a bound by hand")
        f["now"] = max(f["now"], 0)  # code after a return starts from the frame it left
        f["frame"] = max(f["frame"], f["now"])
        target = re.match(r"(?:\w+,\s*)?([0-9a-f]+) <", operands)
        if BRANCHES.match(op) and target:
            f["calls"].append((int(target[1], 16), f["now"]))
        elif op == "blx":
            f["indirect"] = max(f["indirect"] or 0, f["now"])
    return functions


def depth(f, stored, functions):
    """Deepest the stack gets under `f`, in bytes."""
    if "depth" in f:
        return f["depth"]
    f["depth"] = f["frame"]  # what a cycle back to here sees
    best = f["frame"]
    for address, at in f["calls"]:
        if address in functions and functions[address] is not f:
            best = max(best, at + depth(functions[address], stored, functions))
    if f["indirect"] is not None:
        best = max(best, f["indirect"] + max(depth(g, stored, functions) for g in stored if g is not f))
    f["depth"] = best
    return best


sys.setrecursionlimit(10_000)
main()
