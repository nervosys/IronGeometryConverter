# Fuzzing the importers

The parsers are the part of IronGeometry most worth attacking: opening a file
someone else wrote is their entire job, and the CLI, the MCP server, the C ABI
and all six plugin hosts reach them. The allocation bombs fixed in `847d376`
were found by reading the code, which is not a method that scales — these
targets are the method that does.

## Running them

Needs nightly and `cargo-fuzz` (`cargo install cargo-fuzz`):

```sh
cd fuzz
cargo +nightly fuzz run read_detected  -- -max_total_time=300 -max_len=65536
cargo +nightly fuzz run read_as_format -- -max_total_time=300 -max_len=65536
```

Without `-max_total_time` a run continues until it finds something or you stop
it, which is the right mode for an overnight run and the wrong one for a check
before a commit.

Put the build output somewhere with room — these build a full instrumented
copy of the workspace:

```sh
CARGO_TARGET_DIR=/some/large/disk/irongeometry-fuzz cargo +nightly fuzz run ...
```

### On Windows

`cargo-fuzz` enables AddressSanitizer by default, and the target links its
runtime dynamically. If it is not on `PATH` the binary builds fine and then
dies before `main` with `STATUS_DLL_NOT_FOUND` (`0xc0000135`), which looks like
a broken target rather than a missing DLL. Add the MSVC one:

```sh
export PATH="/c/Program Files/Microsoft Visual Studio/18/Community/VC/Tools/MSVC/<version>/bin/Hostx64/x64:$PATH"
```

The version directory changes with the Visual Studio install; find it with
`where /R "C:\Program Files\Microsoft Visual Studio" clang_rt.asan_dynamic-x86_64.dll`.
Alternatively `cargo +nightly fuzz run --sanitizer=none <target>`, which drops
ASan — fine for finding panics and aborts, and the wrong choice if you want the
memory-error detection that is the reason to run ASan in the first place.

## Seed the corpus first

Random bytes almost never get past a magic number, so an unseeded run spends
most of its budget rediscovering that `IRONGEOM` and `solid ` are the ways in
while the parser *behind* the header stays shallow. Seed it from our own
writers:

```sh
cargo run -p iron-formats --example write_seeds -- fuzz/corpus/read_detected
```

That writes a valid file per writable format across four documents — triangles,
quads, an open surface with no volume, and a point cloud — so the writers'
different branches are all represented. IGX goes through its path-based writer
rather than `write_as`, deliberately: an archive is written to a path because it
exists for models too large to hold, and IGX is where finding 8 was, so a corpus
that skipped it would omit the one format with a known bomb.

Re-seeding an existing corpus is fine and expected — libFuzzer grows the
directory as it works, and the seeds simply get overwritten with themselves.

## Minimise the corpus between long runs

```sh
cargo +nightly fuzz cmin read_detected
cargo +nightly fuzz cmin read_as_format
```

This is not housekeeping you can skip on this platform. A corpus left to grow
reached about 4,000 entries here, and after that `cargo fuzz run` exited
**1 immediately after `INITED`, printing nothing at all** — no panic, no
sanitizer report, no artifact, no `Done` line. It reads exactly like a crash
with the message swallowed, and it is not one:

- replaying the whole 3,997-entry corpus with `-runs=0` passed clean;
- the same target against a fresh empty corpus ran 377,705 executions and
  exited 0;
- after `cmin` cut the corpus to 1,692, a 300-second run completed normally.

So the trigger is the size or shape of the grown corpus, not the parsers. The
underlying cause is not isolated — what is established is the reproduction and
the remedy. Budget for it: `cmin` took a few minutes here and roughly halved
both corpora.

The reason to write this down is that the failure mimics a finding. Anyone who
sees a silent exit 1 and a log that stops mid-progress will reasonably assume
the fuzzer found something, and go looking for a bug that is not there.

`fuzz/corpus/` is not tracked. Regenerating it is one command, and a corpus
grows as libFuzzer works, so committing it would mean committing build output
that changes on every run.

A caveat for `read_as_format`: it takes `(Which, &[u8])` through `arbitrary`,
which draws the enum's bytes from the *end* of the input, so a bare file is not
a well-formed input for that target. Seeding it with plain files still helps —
they decode as some format with the body slightly shortened — but it is a weaker
seed than it looks, which is worth knowing rather than assuming the corpus does
more than it does.

## The two targets

**`read_detected`** feeds arbitrary bytes to `Registry::read`, which sniffs the
format and dispatches. This is the real front door, so a crash here is reachable
by a user double-clicking a file.

**`read_as_format`** picks the format from the input and calls
`Registry::read_as`, skipping detection. Without this, a parser behind a strict
magic-number check is nearly unreachable by random input and the fuzzer burns
its whole budget guessing headers. It is not an artificial entry point:
`read_as` is public, the CLI exposes it as a format override, and a user who
picks the wrong entry in an importer dialog arrives here with a file the parser
never expected.

Its format list is written out with no wildcard arm, so a format added to
`Format` without a line there fails to compile rather than going quietly
unfuzzed.

## What counts as a finding

Only that a call **returns**. An `Err` is a correct, expected outcome — the
targets deliberately ignore which answer comes back. What must not happen:

- a **panic**, which kills a Rust host and which `catch_unwind` in `iron-ffi`
  converts into an error only at the C boundary;
- an **abort**, which nothing can catch. `Vec::with_capacity` aborts rather than
  returning an error when it cannot allocate, and that is precisely how a
  nineteen-byte file used to take FreeCAD and Unreal down with it;
- a **hang**, which libFuzzer reports against its own timeout.

`overflow-checks` is on in this profile even though it is a release build. A
size computed by wrapping arithmetic is how a bounds check gets skipped, and a
fuzzer that lets it wrap silently would walk straight past the bug.

## When one fires

`cargo fuzz` writes the input to `fuzz/artifacts/<target>/`. Reproduce it with:

```sh
cargo +nightly fuzz run <target> fuzz/artifacts/<target>/<file>
```

Then do what `847d376` did: turn the input into a named regression test next to
the parser it broke, carrying the measured symptom, so the reason the check
exists outlives the commit that added it. `fuzz/corpus/` and `fuzz/artifacts/`
are not tracked — the reproducer belongs in a test, not in the repository as a
loose blob.
