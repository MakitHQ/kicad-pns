#!/usr/bin/env python3
"""Bundle kicad-pns and all non-system macOS dylibs into a relocatable package."""

import os
import re
import shutil
import subprocess
import sys
from collections import deque
from pathlib import Path

SYSTEM_PREFIXES = ("/System/Library/", "/usr/lib/")


def run(cmd: list[str], check: bool = True) -> str:
    res = subprocess.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
    if check and res.returncode != 0:
        raise RuntimeError(f"Command failed ({res.returncode}): {' '.join(cmd)}\n{res.stderr}")
    return res.stdout


def get_dylib_deps(macho: Path) -> list[str]:
    out = run(["otool", "-L", str(macho)])
    deps: list[str] = []
    for line in out.splitlines()[1:]:
        line = line.strip()
        if not line:
            continue
        dep = line.split(" (compatibility version", 1)[0].strip()
        deps.append(dep)
    return deps


def get_rpaths(macho: Path) -> list[str]:
    out = run(["otool", "-l", str(macho)])
    rpaths: list[str] = []
    lines = out.splitlines()
    for i, line in enumerate(lines):
        if "cmd LC_RPATH" in line:
            for j in range(i + 1, min(i + 6, len(lines))):
                m = re.search(r"path\s+(.+?)\s+\(offset", lines[j])
                if m:
                    rpaths.append(m.group(1))
                    break
    return rpaths


def is_system_lib(dep: str) -> bool:
    return dep.startswith(SYSTEM_PREFIXES)


def resolve_dep(dep: str, requester: Path, search_dirs: list[Path]) -> Path:
    if dep.startswith("@rpath/"):
        rel = dep[len("@rpath/"):]
        for d in search_dirs:
            cand = d / rel
            if cand.exists():
                return cand
    elif dep.startswith("@loader_path/"):
        rel = dep[len("@loader_path/"):]
        cand = requester.parent / rel
        if cand.exists():
            return cand
        for d in search_dirs:
            cand2 = d / Path(rel).name
            if cand2.exists():
                return cand2
    elif dep.startswith("@executable_path/"):
        rel = dep[len("@executable_path/"):]
        for d in search_dirs:
            cand = d / Path(rel).name
            if cand.exists():
                return cand
    else:
        p = Path(dep)
        if p.exists():
            return p
        for d in search_dirs:
            cand = d / p.name
            if cand.exists():
                return cand
    raise FileNotFoundError(f"Cannot resolve dylib '{dep}' requested by {requester}")


def main() -> None:
    if len(sys.argv) != 5:
        print("Usage: bundle_dylibs.py <binary> <frameworks_dir> <env_lib_dir> <stage_dir>", file=sys.stderr)
        sys.exit(2)

    src_bin = Path(sys.argv[1]).resolve()
    frameworks_dir = Path(sys.argv[2]).resolve()
    env_lib_dir = Path(sys.argv[3]).resolve()
    stage_dir = Path(sys.argv[4]).resolve()
    sign_identity = os.environ.get("CODESIGN_IDENTITY", "-")

    search_dirs = [frameworks_dir, env_lib_dir]
    bin_dir = stage_dir / "bin"
    lib_dir = stage_dir / "lib"
    if stage_dir.exists():
        shutil.rmtree(stage_dir)
    bin_dir.mkdir(parents=True)
    lib_dir.mkdir(parents=True)

    dst_bin = bin_dir / src_bin.name
    shutil.copy2(src_bin, dst_bin)
    os.chmod(dst_bin, 0o755)

    # Map real resolved file path -> canonical basename in lib/
    real_to_name: dict[Path, str] = {}
    # Map (staged_macho_path) -> list of (orig_dep_str, canonical_basename)
    rewrites: dict[Path, list[tuple[str, str]]] = {}

    queue: deque[tuple[Path, Path]] = deque([(dst_bin, src_bin)])
    seen_staged: set[Path] = {dst_bin}

    while queue:
        staged_path, orig_path = queue.popleft()
        is_dylib = staged_path.parent == lib_dir
        deps = get_dylib_deps(orig_path)
        self_id = deps[0] if (is_dylib and deps) else None
        dep_list = deps[1:] if is_dylib else deps

        file_rewrites: list[tuple[str, str]] = []
        for dep in dep_list:
            if is_system_lib(dep):
                continue
            resolved = resolve_dep(dep, orig_path, search_dirs)
            real = resolved.resolve()
            if real not in real_to_name:
                # Prefer the real file's basename so aliases converge onto one file
                canon_name = real.name
                # Avoid rare basename collisions from distinct paths
                if canon_name in real_to_name.values():
                    raise RuntimeError(f"Basename collision for {real}")
                real_to_name[real] = canon_name
                dst_lib = lib_dir / canon_name
                shutil.copy2(real, dst_lib)
                os.chmod(dst_lib, 0o755)
                if dst_lib not in seen_staged:
                    seen_staged.add(dst_lib)
                    queue.append((dst_lib, real))
            else:
                canon_name = real_to_name[real]
            file_rewrites.append((dep, canon_name))

        rewrites[staged_path] = file_rewrites

    # Rewrite rpaths, install IDs, and dylib references on every staged Mach-O
    for staged_path, file_rewrites in rewrites.items():
        is_dylib = staged_path.parent == lib_dir

        for rp in get_rpaths(staged_path):
            run(["install_name_tool", "-delete_rpath", rp, str(staged_path)])

        if is_dylib:
            run(["install_name_tool", "-id", f"@loader_path/{staged_path.name}", str(staged_path)])
            run(["install_name_tool", "-add_rpath", "@loader_path", str(staged_path)])
            prefix = "@loader_path"
        else:
            run(["install_name_tool", "-add_rpath", "@executable_path/../lib", str(staged_path)])
            prefix = "@executable_path/../lib"

        seen_pairs: set[tuple[str, str]] = set()
        for old_dep, canon_name in file_rewrites:
            new_dep = f"{prefix}/{canon_name}"
            if old_dep == new_dep or (old_dep, new_dep) in seen_pairs:
                continue
            seen_pairs.add((old_dep, new_dep))
            run(["install_name_tool", "-change", old_dep, new_dep, str(staged_path)])

    # Codesign libraries first, then main executable
    staged_libs = sorted(lib_dir.glob("*.dylib"))
    for lib in staged_libs:
        run(["codesign", "--force", "--sign", sign_identity, str(lib)])
    run(["codesign", "--force", "--sign", sign_identity, str(dst_bin)])

    # Strict linkage & signature audit
    all_machos = staged_libs + [dst_bin]
    for m in all_machos:
        is_dylib = m.parent == lib_dir
        deps = get_dylib_deps(m)
        check_deps = deps[1:] if is_dylib else deps
        if is_dylib and deps:
            if deps[0] != f"@loader_path/{m.name}":
                raise RuntimeError(f"Audit failed: bad install id on {m.name}: {deps[0]}")

        for dep in check_deps:
            if is_system_lib(dep):
                continue
            allowed_prefix = "@loader_path/" if is_dylib else "@executable_path/../lib/"
            if not dep.startswith(allowed_prefix):
                raise RuntimeError(f"Audit failed: external dependency in {m.name}: {dep}")
            target_lib = lib_dir / dep[len(allowed_prefix):]
            if not target_lib.exists():
                raise RuntimeError(f"Audit failed: missing bundled dylib {target_lib} referenced by {m.name}")

        for rp in get_rpaths(m):
            expected_rp = "@loader_path" if is_dylib else "@executable_path/../lib"
            if rp != expected_rp:
                raise RuntimeError(f"Audit failed: unexpected LC_RPATH '{rp}' in {m.name}")

        run(["codesign", "--verify", "--strict", str(m)])

    total_bytes = sum(p.stat().st_size for p in all_machos)
    print(f"Bundled {dst_bin.name} + {len(staged_libs)} dylibs ({total_bytes / (1024 * 1024):.1f} MB uncompressed)")
    print("Linkage audit: PASS (0 external non-system paths)")
    print(f"Codesign verify ({sign_identity}): PASS ({len(all_machos)} Mach-O files)")


if __name__ == "__main__":
    main()
