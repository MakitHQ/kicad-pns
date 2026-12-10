#!/usr/bin/env python3
"""Bundle unified headless KiCad (kicad-cli + kicad-pns + kiface + 3D plugins + optional kicad-python)
and all transitive non-system macOS dylibs into a single relocatable macOS arm64 directory."""

import argparse
import os
import re
import shutil
import subprocess
import sys
import zipfile
from collections import deque
from pathlib import Path

SYSTEM_PREFIXES = ("/System/Library/", "/usr/lib/")

FORBIDDEN_DYLIB_PREFIXES = (
    "libvtk",
    "libngspice",
    "libtk8",
    "libtk9",
    "libtk.",
    "libtcl",
)

EXCLUDED_STDLIB_DIRS = {
    "site-packages",
    "lib-dynload",
    "__pycache__",
    "test",
    "tests",
    "idlelib",
    "tkinter",
    "turtledemo",
    "ensurepip",
    "lib2to3",
    "pydoc_data",
    "venv",
    "curses",
    "distutils",
    "config-3.12-darwin",
}

EXCLUDED_STDLIB_FILES = {
    "turtle.py",
    "antigravity.py",
    "this.py",
}

EXCLUDED_DYNLOAD_PREFIXES = (
    "_tkinter",
    "_curses",
    "readline",
    "_test",
    "_ctypes_test",
    "_xxtestfuzz",
    "xxlimited",
    "xxsubtype",
    "nis",
    "audioop",
)


def run(cmd: list[str], check: bool = True) -> str:
    res = subprocess.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
    if check and res.returncode != 0:
        raise RuntimeError(f"Command failed ({res.returncode}): {' '.join(cmd)}\n{res.stderr}")
    return res.stdout


def get_install_id(macho: Path) -> str | None:
    out = run(["otool", "-D", str(macho)])
    lines = [ln.strip() for ln in out.splitlines()[1:] if ln.strip()]
    return lines[0] if lines else None


def get_dylib_deps(macho: Path) -> tuple[str | None, list[str]]:
    install_id = get_install_id(macho)
    out = run(["otool", "-L", str(macho)])
    raw: list[str] = []
    for line in out.splitlines()[1:]:
        line = line.strip()
        if not line:
            continue
        dep = line.split(" (compatibility version", 1)[0].strip()
        raw.append(dep)
    if install_id is not None and raw and raw[0] == install_id:
        return install_id, raw[1:]
    return install_id, raw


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


def build_trimmed_stdlib_zip(env_py_lib: Path, dst_zip: Path) -> int:
    dst_zip.parent.mkdir(parents=True, exist_ok=True)
    count = 0
    with zipfile.ZipFile(dst_zip, "w", compression=zipfile.ZIP_DEFLATED, compresslevel=6) as zf:
        for root, dirs, files in os.walk(env_py_lib):
            root_path = Path(root)
            rel_root = root_path.relative_to(env_py_lib)
            # Prune excluded directories in-place
            pruned: list[str] = []
            for d in sorted(dirs):
                if d in EXCLUDED_STDLIB_DIRS or d == "__pycache__":
                    continue
                if rel_root == Path(".") and d.startswith("config-"):
                    continue
                pruned.append(d)
            dirs[:] = pruned

            for fname in sorted(files):
                if not fname.endswith(".py"):
                    continue
                if rel_root == Path(".") and fname in EXCLUDED_STDLIB_FILES:
                    continue
                full_path = root_path / fname
                arcname = str((rel_root / fname).as_posix())
                zf.write(full_path, arcname)
                count += 1
    return count


def copy_shared_support(kicad_dir: Path, shared_dir: Path) -> None:
    schemas_dir = shared_dir / "schemas"
    template_dir = shared_dir / "template"
    schemas_dir.mkdir(parents=True, exist_ok=True)
    template_dir.mkdir(parents=True, exist_ok=True)

    schema_sources = [
        kicad_dir / "api" / "schemas",
        kicad_dir / "resources" / "schemas",
        kicad_dir / "kicad" / "pcm" / "schemas",
    ]
    for src_dir in schema_sources:
        if src_dir.is_dir():
            for f in sorted(src_dir.glob("*.json")):
                shutil.copy2(f, schemas_dir / f.name)

    proj_tpl = kicad_dir / "resources" / "project_template" / "kicad.kicad_pro"
    if proj_tpl.is_file():
        shutil.copy2(proj_tpl, template_dir / "kicad.kicad_pro")

    # Minimal clean empty library tables so headless CLI never warns about absent global libs
    (template_dir / "fp-lib-table").write_text("(fp_lib_table\n  (version 7)\n)\n", encoding="utf-8")
    (template_dir / "sym-lib-table").write_text("(sym_lib_table\n  (version 7)\n)\n", encoding="utf-8")


def write_info_plist(contents_dir: Path, kicad_version: str = "10.0.4") -> None:
    # Omit CFBundleExecutable / CFBundlePackageType so macOS codesign signs
    # Contents/MacOS/* as standalone Mach-O executables instead of rejecting
    # top-level bin/ and legal/ directories as "unsealed contents in bundle root".
    plist = f"""<?xml version="1.0" encoding="UTF-8"?>
<!DOCTYPE plist PUBLIC "-//Apple//DTD PLIST 1.0//EN" "http://www.apple.com/DTDs/PropertyList-1.0.dtd">
<plist version="1.0">
<dict>
    <key>CFBundleDevelopmentRegion</key>
    <string>English</string>
    <key>CFBundleIdentifier</key>
    <string>build.makit.kicad-headless</string>
    <key>CFBundleInfoDictionaryVersion</key>
    <string>6.0</string>
    <key>CFBundleName</key>
    <string>KiCadHeadless</string>
    <key>CFBundleShortVersionString</key>
    <string>{kicad_version}</string>
    <key>CFBundleVersion</key>
    <string>{kicad_version}</string>
    <key>LSBackgroundOnly</key>
    <true/>
</dict>
</plist>
"""
    (contents_dir / "Info.plist").write_text(plist, encoding="utf-8")


def rpath_and_prefix_for(staged_path: Path, contents_dir: Path) -> tuple[str, str]:
    rel_parent = staged_path.parent.relative_to(contents_dir)
    if rel_parent == Path("MacOS"):
        return "@executable_path/../Frameworks", "@executable_path/../Frameworks"
    if rel_parent == Path("Frameworks"):
        return "@loader_path", "@loader_path"
    if rel_parent == Path("PlugIns"):
        return "@loader_path/../Frameworks", "@loader_path/../Frameworks"
    if rel_parent == Path("PlugIns/3d"):
        return "@loader_path/../../Frameworks", "@loader_path/../../Frameworks"
    if rel_parent == Path("Python/lib/lib-dynload"):
        return "@loader_path/../../../Frameworks", "@loader_path/../../../Frameworks"
    raise RuntimeError(f"Unsupported Mach-O location inside Contents/: {staged_path}")


def main() -> None:
    parser = argparse.ArgumentParser(description="Stage and audit relocatable kicad-headless bundle.")
    parser.add_argument("--build-dir", required=True, type=Path)
    parser.add_argument("--env-dir", required=True, type=Path)
    parser.add_argument("--kicad-dir", required=True, type=Path)
    parser.add_argument("--stage-dir", required=True, type=Path)
    parser.add_argument("--no-python", action="store_true", help="Skip kicad-python + pcbnew.py bridge")
    args = parser.parse_args()

    build_dir = args.build_dir.resolve()
    env_dir = args.env_dir.resolve()
    kicad_dir = args.kicad_dir.resolve()
    stage_dir = args.stage_dir.resolve()
    sign_identity = os.environ.get("CODESIGN_IDENTITY", "-")

    app_build = build_dir / "kicad" / "KiCad.app" / "Contents"
    search_dirs = [
        d
        for d in [
            app_build / "Frameworks",
            build_dir / "3d-viewer" / "3d_cache" / "sg",
            build_dir / "common",
            build_dir / "api",
            env_dir / "lib",
        ]
        if d.is_dir()
    ]

    if stage_dir.exists():
        shutil.rmtree(stage_dir)

    contents_dir = stage_dir / "Contents"
    macos_dir = contents_dir / "MacOS"
    frameworks_dir = contents_dir / "Frameworks"
    plugins_dir = contents_dir / "PlugIns"
    plugins_3d_dir = plugins_dir / "3d"
    shared_dir = contents_dir / "SharedSupport"
    bin_dir = stage_dir / "bin"

    for d in (macos_dir, frameworks_dir, plugins_dir, plugins_3d_dir, shared_dir, bin_dir):
        d.mkdir(parents=True, exist_ok=True)

    # Required core Mach-O roots: (src_path, dst_path)
    roots: list[tuple[Path, Path]] = [
        (app_build / "MacOS" / "kicad-cli", macos_dir / "kicad-cli"),
        (build_dir / "kicad_pns" / "kicad-pns", macos_dir / "kicad-pns"),
        (app_build / "PlugIns" / "_pcbnew.kiface", plugins_dir / "_pcbnew.kiface"),
        (app_build / "PlugIns" / "_eeschema.kiface", plugins_dir / "_eeschema.kiface"),
        (app_build / "PlugIns" / "3d" / "libs3d_plugin_oce.so", plugins_3d_dir / "libs3d_plugin_oce.so"),
        (app_build / "PlugIns" / "3d" / "libs3d_plugin_vrml.so", plugins_3d_dir / "libs3d_plugin_vrml.so"),
    ]

    for src, _ in roots:
        if not src.is_file():
            raise FileNotFoundError(f"Missing built artifact: {src}")

    # Optional P1 zero-copy kicad-python + pcbnew.py bridge
    src_kpy = build_dir / "kicad_pns" / "kicad-python"
    src_pcbnew_py = build_dir / "pcbnew" / "pcbnew.py"
    with_python = (not args.no_python) and src_kpy.is_file() and src_pcbnew_py.is_file()

    dynload_staged: list[Path] = []
    if with_python:
        roots.append((src_kpy, macos_dir / "kicad-python"))
        py_root = contents_dir / "Python"
        py_lib_dir = py_root / "lib"
        py_dynload_dir = py_lib_dir / "lib-dynload"
        py_site_dir = py_root / "site-packages"
        py_dynload_dir.mkdir(parents=True, exist_ok=True)
        py_site_dir.mkdir(parents=True, exist_ok=True)

        env_py_lib = env_dir / "lib" / "python3.12"
        n_py = build_trimmed_stdlib_zip(env_py_lib, py_lib_dir / "python312.zip")
        print(f"Packed trimmed Python 3.12 stdlib ({n_py} .py modules -> python312.zip)")

        env_dynload = env_py_lib / "lib-dynload"
        for so in sorted(env_dynload.glob("*.so")):
            if any(so.name.startswith(pref) for pref in EXCLUDED_DYNLOAD_PREFIXES):
                continue
            dst_so = py_dynload_dir / so.name
            roots.append((so, dst_so))
            dynload_staged.append(dst_so)

        shutil.copy2(src_pcbnew_py, py_site_dir / "pcbnew.py")
        # 0-byte symlink: _pcbnew.so -> ../../PlugIns/_pcbnew.kiface
        os.symlink("../../PlugIns/_pcbnew.kiface", py_site_dir / "_pcbnew.so")

    # Stage root Mach-O files and seed BFS queue
    queue: deque[tuple[Path, Path]] = deque()
    seen_staged: set[Path] = set()
    real_to_name: dict[Path, str] = {}
    rewrites: dict[Path, list[tuple[str, str]]] = {}

    for src, dst in roots:
        shutil.copy2(src, dst)
        os.chmod(dst, 0o755)
        queue.append((dst, src.resolve()))
        seen_staged.add(dst)

    # Multi-root BFS dylib collection & deduplication into Contents/Frameworks/
    while queue:
        staged_path, orig_path = queue.popleft()
        _, dep_list = get_dylib_deps(orig_path)

        file_rewrites: list[tuple[str, str]] = []
        for dep in dep_list:
            if is_system_lib(dep):
                continue
            resolved = resolve_dep(dep, orig_path, search_dirs)
            real = resolved.resolve()
            if real not in real_to_name:
                canon_name = real.name
                if canon_name in real_to_name.values():
                    raise RuntimeError(f"Basename collision for {real}")
                for forbidden in FORBIDDEN_DYLIB_PREFIXES:
                    if canon_name.lower().startswith(forbidden):
                        raise RuntimeError(f"Forbidden dylib pulled into bundle: {canon_name} (requested by {orig_path})")
                real_to_name[real] = canon_name
                dst_lib = frameworks_dir / canon_name
                shutil.copy2(real, dst_lib)
                os.chmod(dst_lib, 0o755)
                if dst_lib not in seen_staged:
                    seen_staged.add(dst_lib)
                    queue.append((dst_lib, real))
            else:
                canon_name = real_to_name[real]
            file_rewrites.append((dep, canon_name))

        rewrites[staged_path] = file_rewrites

    # Rewrite LC_RPATH, LC_ID_DYLIB, and LC_LOAD_DYLIB on every staged Mach-O
    for staged_path, file_rewrites in rewrites.items():
        expected_rpath, dep_prefix = rpath_and_prefix_for(staged_path, contents_dir)
        for rp in get_rpaths(staged_path):
            run(["install_name_tool", "-delete_rpath", rp, str(staged_path)])

        if get_install_id(staged_path) is not None:
            run(["install_name_tool", "-id", f"@loader_path/{staged_path.name}", str(staged_path)])

        run(["install_name_tool", "-add_rpath", expected_rpath, str(staged_path)])

        seen_pairs: set[tuple[str, str]] = set()
        for old_dep, canon_name in file_rewrites:
            new_dep = f"{dep_prefix}/{canon_name}"
            if old_dep == new_dep or (old_dep, new_dep) in seen_pairs:
                continue
            seen_pairs.add((old_dep, new_dep))
            run(["install_name_tool", "-change", old_dep, new_dep, str(staged_path)])

    # Stage SharedSupport, Info.plist, and bin/ convenience symlinks
    copy_shared_support(kicad_dir, shared_dir)
    write_info_plist(contents_dir, "10.0.4")

    os.symlink("../Contents/MacOS/kicad-cli", bin_dir / "kicad-cli")
    os.symlink("../Contents/MacOS/kicad-pns", bin_dir / "kicad-pns")
    if with_python:
        os.symlink("../Contents/MacOS/kicad-python", bin_dir / "kicad-python")

    # Bottom-up codesigning: Frameworks -> lib-dynload -> PlugIns/3d -> PlugIns -> MacOS
    sign_flags = ["codesign", "--force", "--sign", sign_identity]
    if sign_identity != "-":
        sign_flags.extend(["--options", "runtime", "--timestamp"])

    staged_frameworks = sorted(frameworks_dir.glob("*.dylib"))
    staged_dynload = sorted(dynload_staged)
    staged_3d = sorted(plugins_3d_dir.glob("*.so"))
    staged_kifaces = sorted(plugins_dir.glob("*.kiface"))
    staged_exes = sorted(p for p in macos_dir.iterdir() if p.is_file())

    signing_order = staged_frameworks + staged_dynload + staged_3d + staged_kifaces + staged_exes
    for macho in signing_order:
        run(sign_flags + [str(macho)])

    # Strict linkage, forbidden-prefix, and codesign audit across ALL Mach-O files
    forbidden_path_substrings = ("/opt/homebrew", "/usr/local", "/.env/", "/Applications/KiCad", str(build_dir))
    for macho in signing_order:
        expected_rpath, dep_prefix = rpath_and_prefix_for(macho, contents_dir)
        install_id, deps = get_dylib_deps(macho)
        if install_id is not None and install_id != f"@loader_path/{macho.name}":
            raise RuntimeError(f"Audit failed: bad install id on {macho}: {install_id}")

        for dep in deps:
            if is_system_lib(dep):
                continue
            for bad in forbidden_path_substrings:
                if bad in dep:
                    raise RuntimeError(f"Audit failed: forbidden path '{dep}' in {macho}")
            allowed_prefix = f"{dep_prefix}/"
            if not dep.startswith(allowed_prefix):
                raise RuntimeError(f"Audit failed: unexpected non-system dep '{dep}' in {macho} (expected {allowed_prefix}*)")
            target = frameworks_dir / dep[len(allowed_prefix):]
            if not target.is_file():
                raise RuntimeError(f"Audit failed: missing bundled dylib {target} referenced by {macho}")

        rpaths = get_rpaths(macho)
        if rpaths != [expected_rpath]:
            raise RuntimeError(f"Audit failed: unexpected LC_RPATH {rpaths} in {macho} (expected [{expected_rpath}])")

        run(["codesign", "--verify", "--strict", str(macho)])

    # Verify zero forbidden libraries in Contents/Frameworks
    for lib in staged_frameworks:
        for forbidden in FORBIDDEN_DYLIB_PREFIXES:
            if lib.name.lower().startswith(forbidden):
                raise RuntimeError(f"Audit failed: forbidden library present: {lib.name}")

    macho_bytes = sum(p.stat().st_size for p in signing_order)
    print(f"Bundled {len(staged_exes)} executables, {len(staged_kifaces)} kifaces, {len(staged_3d)} 3D plugins, "
          f"{len(staged_dynload)} python C extensions, and {len(staged_frameworks)} deduplicated Frameworks dylibs "
          f"({macho_bytes / (1024 * 1024):.1f} MB Mach-O total)")
    if with_python:
        print("Python bridge: ENABLED (kicad-python + trimmed stdlib + pcbnew.py + 0-byte _pcbnew.so symlink)")
    else:
        print("Python bridge: DISABLED")
    print(f"Linkage & LC_RPATH audit: PASS (0 external non-system paths across {len(signing_order)} Mach-O files)")
    print(f"Codesign verify ({sign_identity}): PASS ({len(signing_order)} Mach-O files)")


if __name__ == "__main__":
    main()
