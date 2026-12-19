#!/usr/bin/env python3
"""The cart software must not reach the simulator, let alone its ground truth.

Walks every module the cart runtime (gem_drive.cart, which includes the driving
stack gem_drive.autonomy) imports, transitively, and fails if any of them is part
of the sim: gemsys / gemsw (which hold the teacher, the cart-legal ground-truth map,
the pedestrian simulator, the privileged expert) or MetaUrban itself.

  .venv/bin/python -m gemsys.test_boundary
"""
import ast
import sys
from pathlib import Path

ROOTS = [Path(__file__).resolve().parents[3] / "Software" / "gem_drive", Path(__file__).resolve().parents[1]]
FORBIDDEN = ("gemsys", "gemsw", "metaurban")
ENTRY = ["gem_drive.cart", "gem_drive.autonomy"]


def module_file(mod):
    for root in ROOTS:
        p = root / Path(*mod.split("."))
        if p.with_suffix(".py").exists():
            return p.with_suffix(".py")
        if (p / "__init__.py").exists():
            return p / "__init__.py"
    return None


def imports_of(mod):
    f = module_file(mod)
    if f is None:
        return []
    pkg = mod if f.name == "__init__.py" else mod.rsplit(".", 1)[0]
    out = []
    for node in ast.walk(ast.parse(f.read_text())):
        if isinstance(node, ast.Import):
            out += [a.name for a in node.names]
        elif isinstance(node, ast.ImportFrom):
            if node.level:
                base = pkg.split(".")
                base = base[:len(base) - node.level + 1]
                name = ".".join(base + ([node.module] if node.module else []))
            else:
                name = node.module
            out.append(name)
            out += [f"{name}.{a.name}" for a in node.names]
    return out


def main():
    seen, stack, bad = set(), list(ENTRY), []
    parents = {}
    while stack:
        m = stack.pop()
        if m in seen:
            continue
        seen.add(m)
        for dep in imports_of(m):
            if any(dep == f or dep.startswith(f + ".") for f in FORBIDDEN):
                bad.append((m, dep))
            if dep.split(".")[0] in ("gem_drive", "gemsys", "gemsw") and module_file(dep) and dep not in seen:
                parents[dep] = m
                stack.append(dep)
    local = sorted(s for s in seen if module_file(s))
    print("driving stack modules:", ", ".join(local))
    if bad:
        for m, dep in bad:
            print(f"  [FAIL] {m} imports {dep}")
        sys.exit(1)
    print("  [PASS] nothing from the sim is reachable from the cart runtime")


if __name__ == "__main__":
    main()
