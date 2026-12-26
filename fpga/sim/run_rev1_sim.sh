#!/usr/bin/env bash
# ============================================================================
# run_rev1_sim.sh -- run the Rev1 board's testbenches (Icarus Verilog).
# ----------------------------------------------------------------------------
# One manifest per testbench, fpga/sim/rev1/<name>.f, so that two people (or
# two sessions) adding tests never edit the same file:
#
#     # comments and blank lines are ignored
#     tb_rev1_rec_mux                 <- first line: the top module
#     fpga/sim/tb_rev1_rec_mux.sv     <- then one source file per line
#     fpga/rtl/rev1/rec_mux.sv
#     arg: -Ptb_rev1_rec_mux.SEED=7  <- optional: extra iverilog argument
#     timeout: 900                    <- optional: seconds before the run is killed (default 600)
#     post: python3 tools/rev1/check_stream.py fpga/sim/rev1/build/tb_rev1_rec_mux.bin
#                                     <- optional: run after the simulation passes; must exit 0
#
# A testbench passes when the simulator exits 0 AND its output contains
# "ALL CHECKS PASSED" AND every post command exits 0. Testbenches may write
# files under fpga/sim/rev1/build/ (ignored by git); the directory is passed
# to them as +outdir=fpga/sim/rev1/build.
#
#     ./fpga/sim/run_rev1_sim.sh              every manifest
#     ./fpga/sim/run_rev1_sim.sh rec_mux ...  only manifests whose name contains one of these
#
# fpga/sim/run_sim.sh calls this with no arguments, so CI runs everything.
# ============================================================================
set -uo pipefail

cd "$(dirname "$0")/../.."

IV="iverilog -g2012 -I fpga/rtl/rev1 -I fpga/rtl/rx -I fpga/sim"
DIR="fpga/sim/rev1"
OUT="$DIR/build"
mkdir -p "$OUT"

# macOS has no `timeout`, so a small watchdog does the job.
run_limited () {
    local secs="$1"; shift
    "$@" &
    local pid=$!
    ( sleep "$secs"; kill -9 "$pid" 2>/dev/null ) &
    local dog=$!
    wait "$pid"; local rc=$?
    kill "$dog" 2>/dev/null; wait "$dog" 2>/dev/null
    return "$rc"
}

total=0
failed=0
summary=""

shopt -s nullglob
for mf in "$DIR"/*.f; do
    name="$(basename "$mf" .f)"

    if [ "$#" -gt 0 ]; then
        want=0
        for pat in "$@"; do
            case "$name" in *"$pat"*) want=1 ;; esac
        done
        [ "$want" -eq 1 ] || continue
    fi

    top=""; srcs=""; args=""; posts=""; limit=600
    while IFS= read -r line || [ -n "$line" ]; do
        line="${line%$'\r'}"
        case "$line" in
            ''|'#'*)     ;;
            'arg:'*)     args="$args ${line#arg:}" ;;
            'timeout:'*) limit="$(echo "${line#timeout:}" | tr -d ' ')" ;;
            'post:'*)    posts="$posts${line#post:}"$'\n' ;;
            *)           if [ -z "$top" ]; then top="$(echo "$line" | tr -d ' ')"; else srcs="$srcs $line"; fi ;;
        esac
    done < "$mf"

    total=$((total + 1))
    echo
    echo "############################################################"
    echo "## $name  (top: $top)"
    echo "############################################################"

    log="$OUT/$name.log"
    vvp_file="$OUT/$name.vvp"
    result="PASS"

    # shellcheck disable=SC2086
    if ! $IV $args -o "$vvp_file" -s "$top" $srcs > "$log" 2>&1; then
        cat "$log"
        echo "::error::$name failed to compile."
        result="COMPILE-FAIL"
    else
        [ -s "$log" ] && cat "$log"
        run_limited "$limit" vvp "$vvp_file" "+outdir=$OUT" > "$log" 2>&1
        rc=$?
        if [ "$rc" -eq 0 ] && grep -q "ALL CHECKS PASSED" "$log"; then
            tail -n 12 "$log"
            if [ -n "$posts" ]; then
                while IFS= read -r cmd; do
                    [ -n "$cmd" ] || continue
                    echo "-- post:$cmd"
                    if ! bash -c "$cmd"; then
                        echo "::error::$name: post check failed:$cmd"
                        result="POST-FAIL"
                    fi
                done <<< "$posts"
            fi
        else
            cat "$log"
            if [ "$rc" -eq 137 ]; then
                echo "::error::$name was killed after ${limit}s."
                result="TIMEOUT"
            else
                echo "::error::$name reported failures (or did not complete)."
                result="FAIL"
            fi
        fi
    fi

    [ "$result" = "PASS" ] || failed=1
    summary="$summary$(printf '## %-28s %s' "$name" "$result")"$'\n'
done

echo
echo "############################################################"
if [ "$total" -eq 0 ]; then
    echo "## no Rev1 testbenches matched"
else
    printf '%s' "$summary"
fi
echo "############################################################"

if [ "$failed" -eq 0 ]; then
    echo "REV1 SUMMARY: $total/$total testbenches passed."
    exit 0
else
    echo "REV1 SUMMARY: at least one testbench failed."
    exit 1
fi
