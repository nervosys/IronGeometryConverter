#!/usr/bin/env bash
#
# Every gate this project holds itself to, in one command.
#
#   scripts/verify.sh          the gates that should pass before a push
#   scripts/verify.sh --full   those, plus the slow ones
#   scripts/verify.sh --list   what each mode runs, without running it
#
# Why this exists. The security audit's closing finding was not a defect in the
# code; it was that nothing ran the controls except a person who remembered to.
# That failed inside the audit itself: the strict lint gate was verified clean,
# a test written afterwards broke it, and the claim reached a commit message
# unmeasured. A gate you have to remember is not a gate.
#
# Every stage runs even when an earlier one fails, and the summary at the end
# lists all of them. Stopping at the first failure hides the second, and the
# second is often the one that explains the first.

set -u

REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$REPO" || exit 1

MODE=fast
case "${1:-}" in
  --full) MODE=full ;;
  --list) MODE=list ;;
  --help|-h)
    sed -n '2,20p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'
    exit 0
    ;;
  "") ;;
  *) echo "unknown argument: $1 (try --help)" >&2; exit 2 ;;
esac

# A build tree of this size does not belong on the system drive, and sharing one
# target directory with another session means every build queues behind it.
# Both are settings a caller may legitimately override.
if [ -z "${CARGO_TARGET_DIR:-}" ] && [ -d /e ]; then
  export CARGO_TARGET_DIR=E:/irongeometryconverter-verify
fi

names=()
statuses=()
seconds=()

run() {
  local name="$1"; local description="$2"; shift 2
  if [ "$MODE" = list ]; then
    printf '  %-12s %s\n' "$name" "$description"
    return 0
  fi
  printf '\n\033[1m== %s ==\033[0m\n' "$name"
  local start; start=$(date +%s)
  local status=pass
  "$@" || status=fail
  local elapsed=$(( $(date +%s) - start ))
  names+=("$name")
  statuses+=("$status")
  seconds+=("$elapsed")
  printf '   %s in %ss\n' "$status" "$elapsed"
}

# --- the gates ---------------------------------------------------------------

# `-D warnings`, deliberately. The looser gate passed for months while the
# workspace accumulated lints nobody read, which is finding 6 in the audit.
clippy()      { cargo clippy --workspace --all-targets -- -D warnings; }

# rustfmt, over the workspace and the fuzz crate, which is a workspace of its
# own. Formatting that drifts ends up in some later, unrelated diff.
fmt()         { cargo fmt --all -- --check && cargo fmt --manifest-path fuzz/Cargo.toml --all -- --check; }

# The conformance test over several seeds takes two to four minutes on its own,
# which is too slow for something meant to run before every push. It is in
# --full, not skipped.
tests_fast()  { cargo test --workspace -- --skip conformance_holds_across_several_seeds; }
tests_slow()  { cargo test -p igc-agent --lib conformance_holds_across_several_seeds; }

# Licences, sources, wildcard versions and yanked crates. Absence of a policy is
# what this catches, so it fails loudly rather than warning.
deny()        { cargo deny check; }

# RustSec advisories. Needs the network, so it is allowed to be the reason a
# --full run is the slower one.
advisories()  { cargo audit; }

# The importers, briefly. Not assurance — a smoke test that the harness still
# builds and that nothing obvious regressed. Real sessions are minutes to hours
# and are run by hand; see fuzz/README.md.
fuzz_smoke() {
  if ! rustup toolchain list 2>/dev/null | grep -q '^nightly'; then
    echo "skipped: no nightly toolchain, which cargo-fuzz requires"
    return 0
  fi
  if ! cargo fuzz --version >/dev/null 2>&1; then
    echo "skipped: cargo-fuzz not installed (cargo install cargo-fuzz)"
    return 0
  fi
  ( cd fuzz && cargo +nightly fuzz run read_detected -- -max_total_time=60 -max_len=65536 )
}

if [ "$MODE" = list ]; then
  echo "fast:"
fi
run fmt         "cargo fmt --check, workspace and fuzz crate"                fmt
run clippy      "cargo clippy --workspace --all-targets -- -D warnings" clippy
run tests       "cargo test --workspace (without the slow conformance test)"  tests_fast
run deny        "cargo deny check — licences, sources, wildcards, yanked"      deny

if [ "$MODE" != fast ]; then
  [ "$MODE" = list ] && echo "full adds:"
  run conformance "the conformance test over several seeds (minutes)"          tests_slow
  run advisories  "cargo audit against the RustSec database (needs network)"   advisories
  run fuzz-smoke  "60 seconds of read_detected, if nightly and cargo-fuzz"     fuzz_smoke
fi

[ "$MODE" = list ] && exit 0

# --- summary -----------------------------------------------------------------

printf '\n\033[1m== summary ==\033[0m\n'
failed=0
for i in "${!names[@]}"; do
  if [ "${statuses[$i]}" = fail ]; then
    printf '  \033[31mFAIL\033[0m  %-14s %ss\n' "${names[$i]}" "${seconds[$i]}"
    failed=$((failed + 1))
  else
    printf '  pass  %-14s %ss\n' "${names[$i]}" "${seconds[$i]}"
  fi
done

if [ "$failed" -gt 0 ]; then
  printf '\n%d of %d gates failed\n' "$failed" "${#names[@]}"
  exit 1
fi
printf '\nall %d gates passed\n' "${#names[@]}"
