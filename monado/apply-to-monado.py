#!/usr/bin/env python3
# Copyright 2026, Patrick Carey
# SPDX-License-Identifier: BSL-1.0
"""apply-to-monado.py -- add the PenguinLens RayNeo driver to an unmodified Monado tree.

Usage:
    apply-to-monado.py <monado-tree>                 copy the sources in and register the driver (idempotent)
    apply-to-monado.py --check <monado-tree>         only verify that every line this script looks for is there (exit 1
                                                     on a miss: this Monado differs from the one named below)
    apply-to-monado.py --check-copies <monado-tree>  every copied file equals its source here, and no stray file in
                                                     the copied folders (exit 1 naming the first that differs)
    apply-to-monado.py --revert <monado-tree>        undo: remove the copied files, strip the inserted lines
    --drivers rayneo is accepted with each, and is the default.

Then configure Monado with -DXRT_BUILD_DRIVER_PENGUIN_RAYNEO=ON, and run its service with PENGUIN_RAYNEO_ENABLE=1.

What it changes in the tree (each insertion carries a marker, so a second run is a no-op):
    CMakeLists.txt                          the option (after ROKID's), the AVAILABLE_DRIVERS entry, the summary line
    src/xrt/drivers/CMakeLists.txt          the core's and the driver's static libraries (before XRT_BUILD_SAMPLES), and
                                            the 2D tool, penguinlens-2d, installed to the binary folder. Its --version
                                            prints this checkout's commit: the full sha, "<sha>-dirty" with uncommitted
                                            changes under monado/, src/ or include/, "unknown" outside a git checkout.
                                            A later apply from another commit rewrites that one line
    src/xrt/targets/common/CMakeLists.txt   the builder source and link (before the ANDROID block)
    src/xrt/targets/common/target_lists.c   the include (after PS VR2's) and the builder entry (right after the
                                            simulated builder, above every hardware builder)
    src/xrt/drivers/penguin_rayneo/         the driver, the 2D tool, and under core/ every file named in
                                            monado/core-files.txt. src/ and include/ here must hold exactly those files
    src/xrt/targets/common/target_builder_penguin_rayneo.c

Written for Monado ded98428a572b264eaea6917895c85f7d131bcbe. A tree applied by an older version of this script is
refused before anything is written: --revert it, then apply again.
"""
import argparse
import os
import re
import shutil
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(HERE)
CORE_LIST = "monado/core-files.txt"
MARKS = {"rayneo": "penguin_rayneo (apply-to-monado.py)"}


# ---- the RayNeo core: the files under src/ and include/, checked against a written list

def core_list(repo):
    """The files named in monado/core-files.txt, one per line."""
    path = os.path.join(repo, CORE_LIST)
    try:
        with open(path, encoding="utf-8") as f:
            found = [l.strip() for l in f if l.strip() and not l.startswith("#")]
    except OSError as e:
        raise SystemExit(f"!! the list of the core's files cannot be read: {e}")
    if not found:
        raise SystemExit(f"!! {path} names no file")
    return sorted(found)


def core_glob(repo):
    out = []
    for top in ("src", "include"):
        for dirpath, dirnames, filenames in os.walk(os.path.join(repo, top)):
            dirnames.sort()
            for name in sorted(filenames):
                out.append(os.path.relpath(os.path.join(dirpath, name), repo).replace(os.sep, "/"))
    return sorted(out)


def core_files(repo):
    """The core's files (relative paths), or SystemExit naming what differs from the list."""
    files = core_glob(repo)
    want = core_list(repo)
    extra = sorted(set(files) - set(want))
    missing = sorted(set(want) - set(files))
    if extra or missing:
        raise SystemExit(f"!! the core under {repo}/src and include differs from {CORE_LIST}: "
                         f"not in the list {extra}, missing {missing}")
    return files


# ---- the driver

TOOL_SRC = "tools/penguin_rayneo_2d.c"                         # the 2D tool, under monado/ here
TOOL_COPY = "src/xrt/drivers/penguin_rayneo/penguin_rayneo_2d.c"  # its copy in the Monado tree
TOOL_NAME = "penguinlens-2d"                                     # the installed name
TOOL_ADD = f"\tadd_executable({TOOL_NAME} penguin_rayneo/penguin_rayneo_2d.c)"
TOOL_INSTALL = f"\tinstall(TARGETS {TOOL_NAME} RUNTIME DESTINATION ${{CMAKE_INSTALL_BINDIR}})"
TOOL_COMMIT_PREFIX = f"\ttarget_compile_definitions({TOOL_NAME} PRIVATE "  # the one line a later apply may rewrite
_TOOL_COMMIT_OVERRIDE = None                                     # a stand-in for this checkout's commit


def tool_commit_of(header_commit):
    """The 2D tool's P2D_COMMIT from penguinlens_commit(): the sha, "<sha>-dirty" with
    uncommitted changes, "unknown" outside a git checkout (one word: no space or parenthesis to quote)."""
    if header_commit.startswith("unknown"):
        return "unknown"
    sha = header_commit.split(" ", 1)[0]
    return sha + ("-dirty" if header_commit != sha else "")


def tool_commit():
    return _TOOL_COMMIT_OVERRIDE if _TOOL_COMMIT_OVERRIDE is not None else tool_commit_of(penguinlens_commit())


def tool_commit_line(commit):
    """CMake: a quoted argument with escaped quotes, so the compiler gets -DP2D_COMMIT=\\"<commit>\\" (a C string)."""
    return f'{TOOL_COMMIT_PREFIX}"P2D_COMMIT=\\"{commit}\\"")'


def cmake_driver_block_rayneo(core, commit):
    srcs = [f"\t\tpenguin_rayneo/core/{f}" for f in core if f.endswith(".c")]
    tool = [
        "\t# the 2D tool: puts the glasses back in 2D after a service that died (a host of the core, no driver code).",
        "\t# Threads::Threads, not xrt-pthreads: that one also defines _GNU_SOURCE, which the tool defines itself.",
        "\t# P2D_COMMIT: the PenguinLens commit its --version prints",
        TOOL_ADD,
        tool_commit_line(commit),
        f"\ttarget_compile_options({TOOL_NAME} PRIVATE -Wall -Wextra)",
        f"\ttarget_link_libraries({TOOL_NAME} PRIVATE drv_penguin_rayneo_core ${{LIBUSB1_LIBRARIES}} m "
        "Threads::Threads)",
        TOOL_INSTALL,
    ]
    return [
        "if(XRT_BUILD_DRIVER_PENGUIN_RAYNEO) # " + MARKS["rayneo"],
        "\t# the RayNeo core, its own static library: the driver and the 2D tool link it. The host's tick runs the",
        "\t# core's stall check (no watchdog thread of the core's own). Our targets ask for -Wall -Wextra themselves,",
        "\t# whatever flags the build was configured with",
        "\tadd_library(",
        "\t\tdrv_penguin_rayneo_core STATIC",
        *srcs,
        "\t\t)",
        "\ttarget_include_directories(",
        "\t\tdrv_penguin_rayneo_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/penguin_rayneo/core/include",
        "\t\tPRIVATE ${LIBUSB1_INCLUDE_DIRS}",
        "\t\t)",
        "\ttarget_compile_definitions(drv_penguin_rayneo_core PUBLIC RO_HOST_RUNS_STALL_CHECK)",
        "\ttarget_compile_options(drv_penguin_rayneo_core PRIVATE -Wall -Wextra)",
        "\ttarget_link_libraries(drv_penguin_rayneo_core PRIVATE xrt-pthreads ${LIBUSB1_LIBRARIES} m)",
        "\tadd_library(",
        "\t\tdrv_penguin_rayneo STATIC",
        "\t\tpenguin_rayneo/penguin_rayneo_hmd.c",
        "\t\tpenguin_rayneo/penguin_rayneo_host.c",
        "\t\tpenguin_rayneo/penguin_rayneo_interface.h",
        "\t\tpenguin_rayneo/penguin_rayneo_prh.h",
        "\t\tpenguin_rayneo/penguin_glasses_record.h",
        "\t\t)",
        "\ttarget_compile_options(drv_penguin_rayneo PRIVATE -Wall -Wextra)",
        "\ttarget_link_libraries(",
        "\t\tdrv_penguin_rayneo PRIVATE drv_penguin_rayneo_core xrt-interfaces aux_util aux_os aux_math xrt-pthreads m",
        "\t\t)",
        *tool,
        "\tlist(APPEND ENABLED_HEADSET_DRIVERS penguin_rayneo)",
        "endif()",
        "",
    ]


def rayneo_edits(core=None):
    mark = MARKS["rayneo"]
    return [
        dict(file="CMakeLists.txt", anchor=r'^option_with_deps\(XRT_BUILD_DRIVER_ROKID ', where="after",
             needle=f'option_with_deps(XRT_BUILD_DRIVER_PENGUIN_RAYNEO "Enable the PenguinLens RayNeo glasses '
                    f'driver" DEPENDS XRT_HAVE_LIBUSB) # {mark}'),
        dict(file="CMakeLists.txt", anchor=r'^\t"ROKID"$', where="after", needle=f'\t"PENGUIN_RAYNEO" # {mark}'),
        dict(file="CMakeLists.txt", anchor=r'^message\(STATUS "#    DRIVER_ROKID:', where="after",
             needle=f'message(STATUS "#    DRIVER_PENGUIN_RAYNEO:       ${{XRT_BUILD_DRIVER_PENGUIN_RAYNEO}}") '
                    f'# {mark}'),
        dict(file="src/xrt/drivers/CMakeLists.txt", anchor=r'^if\(XRT_BUILD_SAMPLES\)$', where="before",
             needle="\t\tdrv_penguin_rayneo STATIC", volatile=TOOL_COMMIT_PREFIX,
             text=cmake_driver_block_rayneo(core or [], tool_commit() if core is not None else "unknown")),
        dict(file="src/xrt/targets/common/CMakeLists.txt", anchor=r'^if\(ANDROID\)$', where="before",
             needle="\ttarget_sources(target_lists PRIVATE target_builder_penguin_rayneo.c)",
             text=[
                 f"if(XRT_BUILD_DRIVER_PENGUIN_RAYNEO) # {mark}",
                 "\ttarget_sources(target_lists PRIVATE target_builder_penguin_rayneo.c)",
                 "\tset_source_files_properties(target_builder_penguin_rayneo.c PROPERTIES COMPILE_OPTIONS "
                 '"-Wall;-Wextra")',
                 "\ttarget_link_libraries(target_lists PRIVATE drv_penguin_rayneo)",
                 "endif()",
                 "",
             ]),
        dict(file="src/xrt/targets/common/target_lists.c", anchor=r'^#include "psvr2/psvr2_interface.h"$',
             where="after-endif", needle='#include "penguin_rayneo/penguin_rayneo_interface.h"',
             text=["", f"#ifdef XRT_BUILD_DRIVER_PENGUIN_RAYNEO // {mark}",
                   '#include "penguin_rayneo/penguin_rayneo_interface.h"', "#endif"]),
        # above every hardware builder (PS VR2 included), below the test builders
        dict(file="src/xrt/targets/common/target_lists.c", anchor=r'^#endif // T_BUILDER_SIMULATED$',
             where="after", needle="    t_builder_penguin_rayneo_create,",
             text=["", f"#ifdef XRT_BUILD_DRIVER_PENGUIN_RAYNEO // {mark}", "    t_builder_penguin_rayneo_create,",
                   "#endif // XRT_BUILD_DRIVER_PENGUIN_RAYNEO"]),
    ]


def rayneo_copies(core=None):
    out = []
    d = os.path.join(HERE, "src/xrt/drivers/penguin_rayneo")
    for f in sorted(os.listdir(d)):
        out.append((os.path.join(d, f), f"src/xrt/drivers/penguin_rayneo/{f}"))
    out.append((os.path.join(HERE, "src/xrt/drivers/penguin_glasses/penguin_glasses_record.h"),
                "src/xrt/drivers/penguin_rayneo/penguin_glasses_record.h"))
    out.append((os.path.join(HERE, "src/xrt/targets/common/target_builder_penguin_rayneo.c"),
                "src/xrt/targets/common/target_builder_penguin_rayneo.c"))
    out.append((os.path.join(HERE, TOOL_SRC), TOOL_COPY))
    for f in core or []:
        out.append((os.path.join(REPO, f), f"src/xrt/drivers/penguin_rayneo/core/{f}"))
    return out


# a driver: its edits, its copies, and the folders and files it owns in the tree (--check-copies refuses a stray file
# in the folders, --revert removes both)
DRIVERS = {
    "rayneo": dict(edits=rayneo_edits, copies=rayneo_copies, dirs=["src/xrt/drivers/penguin_rayneo"],
                   files=["src/xrt/targets/common/target_builder_penguin_rayneo.c"]),
}


def driver_edits(name, core=None):
    """Each edit: file, one-line anchor regex (must match exactly one line), where to insert relative to it, the line
    that proves the edit is already there (needle; alt_needles: older texts of it), the lines to insert, and (volatile)
    the prefix of the one line of them a later apply rewrites in place (the 2D tool's commit)."""
    edits = DRIVERS[name]["edits"](core)
    for e in edits:
        e.setdefault("text", [e["needle"]])
        e.setdefault("alt_needles", [])
        e.setdefault("volatile", None)
    return edits


def driver_copies(name, core=None):
    """[(absolute source, path in the Monado tree)] for one driver."""
    return DRIVERS[name]["copies"](core)


def plan(drivers):
    core = core_files(REPO) if "rayneo" in drivers else None
    edits, copies = [], []
    for d in drivers:
        edits += driver_edits(d, core)
        copies += driver_copies(d, core)
    return edits, copies


def read(path):
    with open(path, encoding="utf-8") as f:
        return f.read().split("\n")


def write(path, lines):
    with open(path, "w", encoding="utf-8", newline="\n") as f:
        f.write("\n".join(lines))


def contains_run(lines, run):
    """True when run (a list of lines) appears in lines as consecutive lines."""
    n = len(run)
    return any(lines[i:i + n] == run for i in range(len(lines) - n + 1))


def without_volatile(lines, prefix):
    """lines with the volatile line cut to its prefix: an insertion that differs only in the commit is the same one."""
    return [prefix if prefix and l.startswith(prefix) else l for l in lines]


def find_anchor(lines, regex):
    rx = re.compile(regex)
    return [i for i, l in enumerate(lines) if rx.search(l)]


def check(tree, drivers=None, quiet=False):
    """Every anchor exactly once. Returns the list of problems (empty = OK)."""
    drivers = drivers or tuple(DRIVERS)
    problems = []
    edits = []
    for d in drivers:
        edits += driver_edits(d)
    for e in edits:
        path = os.path.join(tree, e["file"])
        if not os.path.isfile(path):
            problems.append(f"{e['file']}: file missing")
            continue
        lines = read(path)
        hits = find_anchor(lines, e["anchor"])
        if len(hits) != 1:
            problems.append(f"{e['file']}: anchor {e['anchor']!r} matched {len(hits)} lines, need exactly 1")
        elif e["where"] == "after-endif":
            j = hits[0] + 1
            if j >= len(lines) or not lines[j].startswith("#endif"):
                problems.append(f"{e['file']}: line after anchor {e['anchor']!r} is not an #endif")
    for rel in ("src/xrt/drivers", "src/xrt/targets/common"):
        if not os.path.isdir(os.path.join(tree, rel)):
            problems.append(f"{rel}: directory missing")
    problems = list(dict.fromkeys(problems))
    if not quiet:
        for p in problems:
            print(f"!! {p}")
        if not problems:
            print(f">> check OK: all {len(edits)} anchors of {','.join(drivers)} present in {tree}")
    return problems


def apply(tree, drivers=None, quiet=False):
    drivers = drivers or tuple(DRIVERS)
    problems = check(tree, drivers, quiet=True)
    if problems:
        for p in problems:
            print(f"!! {p}")
        print("!! not applying: the tree does not look like the Monado this script was written for")
        return 2
    edits, copies = plan(drivers)
    # an insertion whose needle is there but not its whole text was made by an older version of this script (e.g. a
    # rayneo block without the 2D tool): a skip would keep the old lines, a second insert would define the targets
    # twice. Refused before anything is written.
    for e in edits:
        lines = read(os.path.join(tree, e["file"]))
        if (e["needle"] in lines and not any(a in lines for a in e["alt_needles"])
                and not contains_run(without_volatile(lines, e["volatile"]), without_volatile(e["text"], e["volatile"]))):
            print(f"!! {e['file']}: an older insertion of {e['needle'].strip()!r} is there; run --revert, then apply "
                  f"again")
            return 2
    for src, rel in copies:
        dst = os.path.join(tree, rel)
        os.makedirs(os.path.dirname(dst), exist_ok=True)
        shutil.copyfile(src, dst)

    n_inserted = n_skipped = n_updated = 0
    for e in edits:
        path = os.path.join(tree, e["file"])
        lines = read(path)
        if any(a in lines for a in e["alt_needles"]):
            n_skipped += 1
            continue
        if e["needle"] in lines:
            n_skipped += 1
            new = [l for l in e["text"] if e["volatile"] and l.startswith(e["volatile"])]
            old = [i for i, l in enumerate(lines) if e["volatile"] and l.startswith(e["volatile"])]
            if len(new) == 1 and len(old) == 1 and lines[old[0]] != new[0]:
                lines[old[0]] = new[0]  # the same insertion from another commit: only its commit line changes
                write(path, lines)
                n_updated += 1
            continue
        i = find_anchor(lines, e["anchor"])[0]
        at = {"after": i + 1, "before": i, "after-endif": i + 2}[e["where"]]
        lines[at:at] = e["text"]
        write(path, lines)
        n_inserted += 1
    if not quiet:
        print(f">> applied {','.join(drivers)} to {tree}: {len(copies)} files copied, {n_inserted} insertions, "
              f"{n_skipped} already present" + (f" ({n_updated} commit line rewritten)" if n_updated else ""))
        for rel in sorted({e["file"] for e in edits}):
            text = read(os.path.join(tree, rel))
            counts = ", ".join(f"{sum(1 for l in text if 'PENGUIN_' + d.upper() in l)} PENGUIN_{d.upper()}"
                               for d in drivers)
            print(f"   {rel}: {counts} lines")
    return 0


def check_copies(tree, drivers=None, quiet=False):
    """Every copy byte-equal to its source, and no stray file in a driver's folders. Returns the first problem."""
    drivers = drivers or tuple(DRIVERS)
    _, copies = plan(drivers)
    problems = []
    want = set()
    for src, rel in copies:
        want.add(rel)
        dst = os.path.join(tree, rel)
        if not os.path.isfile(dst):
            problems.append(f"{rel}: missing in the tree")
            break
        with open(src, "rb") as a, open(dst, "rb") as b:
            same = a.read() == b.read()
        if not same:
            problems.append(f"{rel}: differs from {os.path.relpath(src, REPO)}")
            break
    if not problems:
        for d in drivers:
            for top in DRIVERS[d]["dirs"]:
                for dirpath, _, filenames in os.walk(os.path.join(tree, top)):
                    for name in sorted(filenames):
                        rel = os.path.relpath(os.path.join(dirpath, name), tree).replace(os.sep, "/")
                        if rel not in want:
                            problems.append(f"{rel}: a stray file in the driver's folder (no source here)")
    if not quiet:
        for p in problems[:1]:
            print(f"!! check-copies: {p}")
        if not problems:
            print(f">> check-copies OK: {len(copies)} files of {','.join(drivers)} byte-equal in {tree}")
    return problems[:1]


def revert(tree, drivers=None, quiet=False):
    drivers = drivers or tuple(DRIVERS)
    for d in drivers:
        for rel in DRIVERS[d]["dirs"] + DRIVERS[d]["files"]:
            path = os.path.join(tree, rel)
            if os.path.isdir(path):
                shutil.rmtree(path)
            elif os.path.isfile(path):
                os.remove(path)
    marks = [MARKS[d] for d in drivers]
    files = sorted({e["file"] for d in drivers for e in driver_edits(d)})
    for rel in files:
        path = os.path.join(tree, rel)
        if not os.path.isfile(path):
            continue
        lines = read(path)
        out = []
        i = 0
        while i < len(lines):
            l = lines[i]
            if not any(m in l for m in marks):
                out.append(l)
                i += 1
                continue
            if not l.lstrip().startswith(("if(", "#ifdef")):
                i += 1  # a single marked line
                continue
            is_cmake = l.lstrip().startswith("if(")
            i += 1
            while i < len(lines) and not (lines[i].strip() == "endif()" if is_cmake else lines[i].startswith("#endif")):
                i += 1
            i += 1  # the end line
            if is_cmake and i < len(lines) and lines[i] == "":
                i += 1  # the blank line the cmake insert added after the block
            if not is_cmake and out and out[-1] == "":
                out.pop()  # the blank line the C insert added before the block
        write(path, out)
    if not quiet:
        print(f">> reverted {','.join(drivers)} in {tree} (markers removed; verify with git diff)")
    return 0


# ---- the commit this checkout is at

def git_out(*args):
    try:
        return subprocess.run(["git", *args], capture_output=True, text=True, check=True).stdout.strip()
    except (OSError, subprocess.CalledProcessError):
        return None


def penguinlens_commit(repo=REPO):
    # the checkout's own .git (a folder, or a worktree's file): without the check, a copy of this tree inside some
    # other git work tree would be stamped with that repository's commit
    if not os.path.exists(os.path.join(repo, ".git")):
        return "unknown (not a git checkout)"
    sha = git_out("-C", repo, "rev-parse", "HEAD")
    if not sha:
        return "unknown (not a git checkout)"
    dirty = git_out("-C", repo, "status", "--porcelain", "--", "monado", "src", "include")
    return sha + (" (with uncommitted changes)" if dirty else "")


def main(argv):
    ap = argparse.ArgumentParser(add_help=False)
    ap.add_argument("--check", action="store_true")
    ap.add_argument("--check-copies", action="store_true")
    ap.add_argument("--revert", action="store_true")
    ap.add_argument("--drivers", default=",".join(DRIVERS))
    ap.add_argument("-h", "--help", action="store_true")
    ap.add_argument("paths", nargs="*")
    a = ap.parse_args(argv[1:])
    if a.help:
        print(__doc__)
        return 0
    asked = [d for d in a.drivers.split(",") if d]
    unknown = [d for d in asked if d not in DRIVERS]
    if unknown:
        print(f"!! unknown driver(s) {','.join(unknown)}: this script holds {','.join(DRIVERS)}")
        return 2
    drivers = tuple(d for d in DRIVERS if d in asked)
    if not drivers or sum([a.check, a.check_copies, a.revert]) > 1 or len(a.paths) != 1:
        print(__doc__)
        return 2
    tree = os.path.abspath(a.paths[0])
    if a.check:
        return 1 if check(tree, drivers) else 0
    if a.check_copies:
        return 1 if check_copies(tree, drivers) else 0
    if a.revert:
        return revert(tree, drivers)
    return apply(tree, drivers)


if __name__ == "__main__":
    sys.exit(main(sys.argv))
