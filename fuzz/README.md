# Fuzzing the importers

The parsers are the part of IronGeometryConverter most worth attacking: opening a file
someone else wrote is their entire job, and the CLI, the MCP server, the C ABI
and all six plugin hosts reach them. The allocation bombs fixed in `847d376`
were found by reading the code, which is not a method that scales — these
targets are the method that does.

## Running them

Needs nightly and `cargo-fuzz` (`cargo install cargo-fuzz`):

```sh
cd fuzz
cargo +nightly fuzz run read_detected   -- -max_total_time=300 -max_len=65536
cargo +nightly fuzz run read_as_format  -- -max_total_time=300 -max_len=65536
cargo +nightly fuzz run read_named      -- -max_total_time=300 -max_len=65536
cargo +nightly fuzz run postprocess_imported -- -max_total_time=300 -max_len=65536
cargo +nightly fuzz run store_decode    -- -max_total_time=300 -max_len=65536
cargo +nightly fuzz run gltf_round_trip -- -max_total_time=300 -max_len=65536
```

Without `-max_total_time` a run continues until it finds something or you stop
it, which is the right mode for an overnight run and the wrong one for a check
before a commit.

Put the build output somewhere with room — these build a full instrumented
copy of the workspace:

```sh
CARGO_TARGET_DIR=/some/large/disk/irongeometryconverter-fuzz cargo +nightly fuzz run ...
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
cargo run -p iron-formats --example write_seeds -- fuzz/corpus/read_named
cargo run -p iron-formats --example write_seeds -- fuzz/corpus/postprocess_imported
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
cargo +nightly fuzz cmin read_named
cargo +nightly fuzz cmin postprocess_imported
cargo +nightly fuzz cmin store_decode
```

This is not housekeeping you can skip on this platform. A corpus left to grow
crosses a threshold — somewhere above roughly 1,400 entries for one target and
4,000 for another, so it is not a fixed count — and after that `cargo fuzz run`
exited
**1 immediately after `INITED`, printing nothing at all** — no panic, no
sanitizer report, no artifact, no `Done` line. It reads exactly like a crash
with the message swallowed, and it is not one:

- replaying the whole 3,997-entry corpus with `-runs=0` passed clean;
- the same target against a fresh empty corpus ran 377,705 executions and
  exited 0;
- after `cmin` cut the corpus to 1,692, a 300-second run completed normally.

So the trigger is the size or shape of the grown corpus, not the parsers. The
underlying cause is not isolated — what is established is the reproduction and
the remedy, and that the threshold is not a constant: `postprocess_imported`
hit it at 1,416 entries where `read_as_format` had run happily past 3,000.
Budget for it: `cmin` takes a few minutes and roughly halves a corpus
(5,306→1,988, 3,997→1,692, 2,244→1,142 here), keeping the coverage.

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

## Measuring what the fuzzing actually reaches

```sh
rustup component add llvm-tools --toolchain nightly
cargo +nightly fuzz coverage read_named --target-dir /some/large/disk/irongeometryconverter-fuzzcov

LLVM=~/.rustup/toolchains/nightly-<host>/lib/rustlib/<host>/bin
"$LLVM/llvm-cov" report <the built binary> \
  -instr-profile=fuzz/coverage/read_named/coverage.profdata \
  -ignore-filename-regex='(\.cargo|\.rustup|registry|toolchains)'
```

Pass `--target-dir` explicitly: `cargo fuzz coverage` **ignores
`CARGO_TARGET_DIR`** and will put a couple of hundred megabytes next to the
manifest without mentioning it.

Do this, rather than trusting that a target which runs is a target which
reaches. Measuring it here immediately showed `obj.rs` at **1.4% line coverage
under `read_detected`** while `ply.rs` and `off.rs` were at 77% and 80% — OBJ
carries no signature, so with no filename it was not merely hard to reach but
unreachable, and a third of the importer had never executed. That is what
`read_named` exists to fix.

The same numbers show why there is more than one target rather than one
"better" one. They are complementary, not ranked:

Line coverage of each parser, five minutes per target against a seeded corpus:

| | `read_detected` | `read_as_format` | `read_named` |
|---|---|---|---|
| `obj.rs` | 1.4% | 37.4% | **48.9%** |
| `step.rs` | 54.1% | 2.7% | 54.4% |
| `usda.rs` | 74.7% | 5.6% | 39.4% |
| `ply.rs` | 76.8% | 14.3% | 33.2% |
| `points.rs` | 41.3% | 79.9% | 44.6% |
| `off.rs` | 80.1% | 30.5% | 78.7% |
| `dxf.rs` | 10.2% | 31.0% | 23.6% |
| `format.rs` (detection) | 58.2% | 10.6% | 65.1% |

No column dominates. Run all of them.

`postprocess.rs` sat at 0% under all three reader targets, because no
post-processing step is enabled by a default `ImportContext` and so nothing that
merely reads a file calls any of it. `postprocess_imported` closes that hole: it
parses arbitrary bytes and then applies a pipeline whose steps come from the
input too.

It earned its place on its first run, and not where it was aimed. It found an
index-out-of-bounds panic in the PLY *parser* — finding 12 in the audit — that
the three reader targets had collectively been over for tens of minutes. A new
target brings a new corpus and a different route into the same code, which is
worth something regardless of what it was pointed at.

## The six targets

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

**`store_decode`** goes at the storage codec directly: LZ4 decompression,
position decoding including the quantised form whose bounding box travels in the
file, and index decoding. Coverage is why it exists — `codec.rs`, `chunk.rs` and
`tile.rs` were at **0%** under every reader target, because a mutated archive
almost never gets past its manifest and so nothing downstream of the header ever
runs. Downstream of the header is where the compressed payload is. It found
finding 13 on its first run, from an eight-byte input.

It takes no seed corpus: its inputs are raw encoded buffers rather than files,
and `write_seeds` produces files.

**`postprocess_imported`** parses arbitrary bytes and then runs a pipeline of
post-processing steps over the result — welding, triangulating, unifying
winding, generating normals, converting frames. A pipeline is a caller's choice
rather than the file's, so the steps come from the input in order to reach the
code, while the *geometry* those steps operate on still comes from a parser.
Degenerate faces, zero-area triangles and NaN positions arrive the way they
would in the field. An `Err` is a fine answer here too: `Validate` is a step
whose entire job is to fail on a bad document.

**`read_named`** supplies a filename with the extension chosen from the input
and goes through `Registry::read`. This is the normal case — the CLI, the
plugins and the MCP server all arrive with a path — and it is the only way to
reach a format that carries no signature at all. It also exercises the
disagreement path, where the bytes say one thing and the name says another; the
rule the engine holds there is that the bytes win.

**`gltf_round_trip`** reads arbitrary bytes as glTF (or GLB, when they start
with the magic), and whatever reads is written back in both containers and read
again. Two properties are asserted rather than merely survived: the writer
accepts every document the reader produces, and the triangles and points that
went in come back out. Vertex and object counts are not compared — the writer
splits vertices to carry per-corner data and merges primitives that share a
vertex set, both of which change those counts without changing the geometry.

It exists because glTF's next step after reading is almost always writing, to
whatever runtime wanted the model. Seed it from glTF and GLB files only; the
other formats never get past its choice of reader.

The format and extension lists in `read_as_format` and `read_named` are written
out with no wildcard arm, so a format added to `Format` without a line there
fails to compile rather than going quietly unfuzzed.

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
