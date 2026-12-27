# Build, flash and log helpers for the JBC solder station firmware.
#
#   just                 # this list, with examples
#   just build           # the default variant
#   just build-all       # every variant
#   just flash debug && just log debug
#
# Dependencies (Kvasir SDK, chip_atsamd21, kvasir_devices) used to be git
# submodules of this repository; they are now resolved like the templates do it:
# sibling checkouts by default, overridable with
# `just chip_root=/path/to/chip_atsamd21 build` or $KVASIR_ROOT / $CHIP_ROOT /
# $KVASIR_DEVICES_ROOT. If the siblings are not there, no path is passed to
# CMake at all and CMakeLists.txt clones all three with FetchContent into
# build/_deps; the justfile's own tools (fw.py, tidy.py) then come from a
# shallow SDK clone in .kvasir_sdk/ (see kvasir_root below).
#
# Three variants, debug, release and sanitize (kvasir_executable_variants VARIANTS in CMakeLists.txt; debug is not in
# ALL, build-all names all three), so there is no release_log.
#
# Target is an ATSAMD21G17L: 128 KiB flash, 16 KiB RAM.
#
# `just` itself: `sudo pacman -S just` (or `cargo install just`).

set shell := ["bash", "-euo", "pipefail", "-c"]
# Assignments are evaluated when a recipe uses them: the compiler/library mapping (fw.py config) starts python only
# for a recipe that needs a tree, never for a root recipe that merely loads this module.
set lazy := true

root := source_directory()
self := source_file()   # not justfile(): that names the ROOT justfile when loaded as a module
tree := parent_directory(root)
# The ARM compiler: clang (the default) or gcc. `just compiler=gcc build-all` here, or KVASIR_COMPILER=gcc in the
# environment (the work tree's `just compiler=gcc build` sets it for every module). A gcc build has trees of its
# own - the clang tree's name with _gcc - so both stay configured side by side.
compiler := env('KVASIR_COMPILER', 'clang')
# The C and C++ libraries: llvm (libc++ + llvm-libc, clang's default) or newlib (libstdc++ + newlib, gcc's default).
# `just libs=newlib build-all` here, or KVASIR_LIBS in the environment (the work tree's `just libs=newlib build`).
# The compiler's own default keeps the tree name above; the other one adds _newlib (clang) or _llvm (gcc): build,
# build_newlib, build_gcc, build_gcc_llvm.
libs := env('KVASIR_LIBS', if compiler == "gcc" { "newlib" } else { "llvm" })
compiler_suffix := shell('python3 -B "$1" config --compiler "$2" --libs "$3" suffix', fw, compiler, libs)
compiler_flag := shell('python3 -B "$1" config --compiler "$2" --libs "$3" cmake-flags', fw, compiler, libs)
build_dir := root / "build" + compiler_suffix
# No -j on the cmake --build lines: ninja picks its own parallelism (cpus + 2)
# and, under the work tree's `just build`, draws from GNU make's shared job
# pool instead - an explicit -j would opt it out of that pool.

# Kvasir_SDK: $KVASIR_ROOT, else the sibling checkout, else a shallow clone of master (no submodules) in .kvasir_sdk/ -
# only for its tools (fw.py, tidy.py), which every recipe needs before CMake runs; CMake fetches its own copy into
# build/_deps. `just clean-all` removes the clone, the next recipe clones master again.
sibling_sdk := tree / "Kvasir_SDK"
kvasir_root := env('KVASIR_ROOT', if path_exists(sibling_sdk / "tools" / "fw.py") == "true" { sibling_sdk } else { root / ".kvasir_sdk" })
# The shared guard and build-all filter (Kvasir_SDK/tools/fw.py), from the SDK this tree builds with
fw := shell('[ -f "$1/tools/fw.py" ] || [ "$1" != "$2" ] || git clone --quiet --depth 1 https://github.com/kvasir-io/Kvasir_SDK.git "$1" >&2; echo "$1/tools/fw.py"', kvasir_root, root / ".kvasir_sdk")
chip_root := env('CHIP_ROOT', tree / 'chip_atsamd21')
devices_root := env('KVASIR_DEVICES_ROOT', tree / 'kvasir_devices')

probe := ""

variants := "debug release sanitize"
default_variant := "debug"

# This list, with examples. `just` on its own.
default:
    @just --list --unsorted
    @echo ""
    @echo "EXAMPLES"
    @echo "  just build                       {{ default_variant }}, incremental"
    @echo "  just build-all                   every variant"
    @echo "  just flash debug                 build it, then write it to the board"
    @echo "  just log debug                   uc_log_printer on that image"
    @echo ""
    @echo "VARIANTS  {{ variants }}   (no release_log here)"
    @echo "PATHS     KVASIR_ROOT  {{ kvasir_root }}"
    @echo "          CHIP_ROOT    {{ chip_root }}"
    @echo "          DEVICES_ROOT {{ devices_root }}"
    @echo "          (missing ones are cloned by FetchContent into build/_deps)"

# Wipe a build tree the checkout outgrew: a moved source directory, a recorded dependency checkout (any *_ROOT in
# the cache) that no longer exists, a tree configured with another generator (every recipe here drives Ninja), or a
# configure that never finished (an interrupted one leaves a CMakeCache.txt without CMAKE_PROJECT_NAME). Without
# this CMake refuses outright: "the current CMakeCache.txt directory ... is different than the directory".
# Kvasir_SDK/tools/fw.py guard.
[private]
guard:
    @python3 -B "{{ fw }}" guard --tree "{{ build_dir }}" --source "{{ root }}"

# Configure build/ if it is not configured yet (no-op afterwards)
configure: guard
    #!/usr/bin/env bash
    set -euo pipefail
    # build.ninja, not CMakeCache.txt: an interrupted configure leaves a cache and no build files.
    if [ -f "{{ build_dir }}/build.ninja" ]; then exit 0; fi
    # All three roots or none: a half-filled set would mix a sibling SDK with
    # freshly cloned masters of the other two; the tools clone in .kvasir_sdk/
    # has no submodules and never goes to CMake.
    roots=()
    if [ "{{ kvasir_root }}" != "{{ root }}/.kvasir_sdk" ] && [ -d "{{ chip_root }}" ] && [ -d "{{ devices_root }}" ]; then
        roots=(-DKVASIR_ROOT="{{ kvasir_root }}"
               -DCHIP_ROOT="{{ chip_root }}"
               -DKVASIR_DEVICES_ROOT="{{ devices_root }}")
    else
        echo "==> no sibling checkouts; FetchContent will clone into {{ build_dir }}/_deps"
    fi
    # CC/CXX are for the NATIVE sub-builds (uc_log_printer, svd_converter);
    # the ARM toolchain file is chosen by the SDK from COMPILE_TARGET.
    env CC=clang CXX=clang++ cmake -S "{{ root }}" -B "{{ build_dir }}" -G Ninja \
        {{ compiler_flag }} \
        "${roots[@]}" \
        -DUSE_FORCE_FETCH=ON \
        {{ if probe == "" { "" } else { "-DJLINK_PROBE='" + probe + "'" } }}

# Wipe build/ and configure it again
reconfigure: clean configure

# Build one variant (incremental)
build variant=default_variant: configure
    cmake --build "{{ build_dir }}" --target {{ variant }}

# Build every variant. Silence is the pass condition - a warning is a failure.
build-all: configure
    @python3 -B "{{ fw }}" build-all --tree "{{ build_dir }}" --ok "every variant built warning-free" -- {{ variants }}

# Which J-Link the board is on, asked before anything touches it (Kvasir_SDK/tools/fw.py): `just probe=<nickname or
# serial> ...` puts the tree on it, and there it stays; no name anywhere is refused
[private]
_jlink: configure
    @python3 -B "{{ fw }}" jlink --tree "{{ build_dir }}" --want '{{ probe }}'

# Build a variant and write it to the board over J-Link
flash variant=default_variant: _jlink
    cmake --build "{{ build_dir }}" --target flash_{{ variant }}

# Run uc_log_printer against a variant's log
log variant=default_variant: _jlink
    cmake --build "{{ build_dir }}" --target log_{{ variant }}

# Reset the board through the probe
reset: _jlink
    cmake --build "{{ build_dir }}" --target reset

# Attach to the board through the probe without resetting it
connect: configure
    cmake --build "{{ build_dir }}" --target connect

# Every target CMake generates, for when a name is not obvious
targets: configure
    @cmake --build "{{ build_dir }}" --target help | sed 's/^\.\.\. //' | sort

# Remove build/
clean:
    rm -rf "{{ build_dir }}"

# Remove build/, the container-side docker_build/ and the cloned SDK tools (.kvasir_sdk/)
clean-all:
    rm -rf "{{ build_dir }}" "{{ root }}/docker_build" "{{ root }}/.kvasir_sdk"

# --- the remote (tui/, src/remote/) ------------------------------------------

# The host trees (tests/, tui/) build as CI does: Release with its asserts (-O3, no NDEBUG; their CMakeLists' default,
# spelled out). A tree configured otherwise before (Debug, or Release with NDEBUG) is switched in place, once.
release_with_asserts := "-DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_FLAGS_RELEASE=-O3"
ra_in_place := 'grep -qxF CMAKE_BUILD_TYPE:STRING=Release "$dir/CMakeCache.txt" && grep -qxF CMAKE_CXX_FLAGS_RELEASE:STRING=-O3 "$dir/CMakeCache.txt" || cmake "$dir" ' + release_with_asserts + ' > /dev/null'

# The host tests (tests/): the remote protocol, its command handler and ranges, the tui's model and graphs
test:
    #!/usr/bin/env bash
    set -euo pipefail
    dir="{{ root }}/build/tests"
    if [ ! -f "$dir/CMakeCache.txt" ]; then
        hints=()
        [ -d "{{ root }}/build/_deps/glaze-src" ] && hints+=("-DFETCHCONTENT_SOURCE_DIR_GLAZE={{ root }}/build/_deps/glaze-src")
        [ -d "{{ root }}/build/_deps/mp-units-src" ] && hints+=("-DFETCHCONTENT_SOURCE_DIR_MP-UNITS={{ root }}/build/_deps/mp-units-src")
        cmake -S "{{ root }}/tests" -B "$dir" -G Ninja -DCMAKE_CXX_COMPILER=clang++ -DCMAKE_COMPILE_WARNING_AS_ERROR=ON \
            {{ release_with_asserts }} "${hints[@]}"
    else
        {{ ra_in_place }}
    fi
    cmake --build "$dir"
    ctest --test-dir "$dir" --output-on-failure -j{{ num_cpus() }}

# Builds tui/ into build_tui/ on first use (with the glaze the firmware build has already fetched; RTXUI is fetched
# into build_tui itself), then connects to the duplex socket `just log` opens (build/rtt_log/<target>/duplex.0.sock,
# whichever variant runs) - or to the path given: `just tui /dev/ttyUSB0` (SERCOM1 on PA18/PA19, 115200 8N1),
# `just tui x/duplex.0.sock`. `just tui --dump [path] [set=INDEX:VALUE ...] [until=REGEX ...] [for=SECONDS]` prints
# the reports without a screen (`defaults store`: the defaults into the flash); `just tui --render [path] [WxH] [until=REGEX]` the screen once, as text.
# The station's remote (jbc_tui): tip and setpoint graph, state, latch, diagnostics, tunables
[positional-arguments]
tui *args: _tui-build
    "{{ root }}/build_tui/jbc_tui" "$@"

# The station simulated on a unix socket (jbc_fake), for `just tui <sock>` without a board; SIGUSR1 = holder, SIGUSR2 = reset
fake sock="/tmp/jbc_fake.sock" *args="": _tui-build
    "{{ root }}/build_tui/jbc_fake" "{{ sock }}" {{ args }}

# The tui's end-to-end test: jbc_tui --dump and --render against jbc_fake
tui-test: _tui-build
    ctest --test-dir "{{ root }}/build_tui" --output-on-failure -j{{ num_cpus() }}

[private]
_tui-build:
    #!/usr/bin/env bash
    set -euo pipefail
    dir="{{ root }}/build_tui"
    if [ ! -f "$dir/build.ninja" ]; then
        hints=()
        [ -d "{{ root }}/build/_deps/glaze-src" ] && hints+=("-DFETCHCONTENT_SOURCE_DIR_GLAZE={{ root }}/build/_deps/glaze-src")
        [ -d "{{ root }}/build/_deps/mp-units-src" ] && hints+=("-DFETCHCONTENT_SOURCE_DIR_MP-UNITS={{ root }}/build/_deps/mp-units-src")
        env CXX=clang++ cmake -S "{{ root }}/tui" -B "$dir" -G Ninja {{ release_with_asserts }} "${hints[@]}"
    else
        {{ ra_in_place }}
    fi
    cmake --build "$dir"

# --- clang-tidy ----------------------------------------------------------------

# Kvasir_SDK/tools/tidy.py with the SDK's .clang-tidy: findings in this repository fail, the libraries' count as
# foreign. `just tidy --changed`, `just tidy --fix`, `--audit <check>`, `--only '<glob>'`. A gcc tree (compiler=gcc)
# is refused: clang-tidy reads clang command lines only.
# clang-tidy over this firmware's clang tree (exit 0 clean, 1 findings)
[positional-arguments]
tidy *args: configure
    python3 -B "{{ kvasir_root }}/tools/tidy.py" --tree "{{ build_dir }}" --repo "{{ root }}" \
        {{ if path_exists(tree / "tools" / "tidy_keep_workspace.toml") == "true" { "--overlay '" + tree / "tools" / "tidy_keep_workspace.toml" + "'" } else { "" } }} "$@"

# The configured clang tree `tidy` reads, if there is one (the workspace's `just tidy` collects them)
tidy-trees:
    #!/usr/bin/env bash
    set -euo pipefail
    d=$(KVASIR_COMPILER=clang KVASIR_LIBS=llvm just --justfile "{{ source_file() }}" --evaluate build_dir)
    [ ! -f "$d/compile_commands.json" ] || echo "$d"
