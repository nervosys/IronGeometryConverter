# Security Audit

Assessed 16 September 2026, against `847d376`, then re-checked after the
hardening this document describes. Frameworks: CVE/RustSec, MITRE ATT&CK,
NIST FIPS, CMMC 2.0. Findings 16–18 were added on 16 November 2026, found while
bringing the glTF reader up to the full 2.0 specification.

The audit was asked for in two parts — *do we leak private data*, and *assess
against those four frameworks* — and the answers came out differently enough to
keep separate. The privacy answer is short. The framework answer turns on one
observation: **IronGeometryConverter's threat model is not a network service's.** Nothing
here listens on a socket, authenticates a user, or stores a credential. What it
does is open files that someone else wrote, in a process that belongs to
somebody's CAD editor. So the controls that matter are the ones about untrusted
input and blast radius, and most of the access-control catalogue is not
applicable rather than unmet — a distinction worth writing down, because
"not applicable" and "not done" look identical in a spreadsheet.

## Private data

No finding. Specifically checked:

- **No telemetry.** Nothing in the workspace opens a socket, resolves a host, or
  writes to a location the caller did not name. The dependency tree has no HTTP
  client, no analytics crate, and no build script that fetches.
- **No embedded credentials, keys, tokens, or personal paths** in tracked files.
- **No user content in the repository.** Test fixtures are synthetic geometry
  constructed in code — a lopsided sheet, a cube, a sphere — not captured scans.
- **Errors do not echo file contents.** Parser errors name a line, a field and a
  count; they do not quote the bytes, which is what keeps a failing import from
  putting a customer's geometry into someone's log aggregator.
- **Paths in benchmark output** are the ones the operator passed. The benchmark
  harnesses were checked because they print freely; they print sizes and times.

The one place private data *can* travel is where you would expect: an agent
tells the MCP server to write a file, and the file goes where it was told. That
is the feature. Where it is allowed to go is the subject of finding 5.

## Findings

### 1. Parser allocation bombs — fixed before this audit closed

Three parsers reserved memory from a header field. A nineteen-byte OFF file and
a hundred-and-fifty-byte PCD file each terminated the process:

    memory allocation of 96000000000 bytes failed

The severity is not the memory. It is that Rust **aborts** on allocation
failure rather than returning an error, and an abort cannot be caught — so the
`catch_unwind` in `iron-ffi` that stops a panic from crossing into C offered no
protection whatsoever. In Unreal or FreeCAD, the editor disappears with the
user's unsaved work.

- CWE-789 (memory allocation with excessive size value), CWE-400.
- ATT&CK T1204.002 (user execution: malicious file) as delivery, T1499.001
  (endpoint DoS: OS exhaustion flood) as effect.
- Reachable from the CLI, the MCP server, the C ABI and all six plugin hosts.

Fixed in `847d376`. `format::reserve_for(declared, available)` reserves the
smaller of what the file claims and what the remaining input could hold. Binary
STL had always done this; the fix is that check, named and applied uniformly
across `iron-formats` — which, as finding 8 shows, was not the same thing as
applying it everywhere the defect existed.

Fixing it exposed a second defect underneath: with the reservation bounded, the
PCD bomb was *accepted* as a valid empty cloud, because nothing compared the
header's claim to the body. It does now. Three regression tests carry the
attacks and the measured abort message.

### 2. Unsafe code was confined by habit, not by rule — fixed

All 42 `unsafe` occurrences live in `iron-ffi`, where the C ABI requires them.
Nothing else in the workspace had any. But nothing *prevented* a later commit
from adding one to a parser, which is precisely where memory unsafety would be
reachable from a hostile file.

Now `#![forbid(unsafe_code)]` sits at the root of all ten other crates, so the
confinement is a compile error rather than a code-review habit. The build passes
unchanged, which is the evidence that the attribute costs nothing today — the
point is what it costs the day someone tries.

CMMC SC.L2-3.13.4 in spirit; more directly, it is the control that makes the
"audit the unsafe surface" task finite. There is exactly one crate to read.

### 3. Dependency surface — clean, and now checked rather than remembered

`cargo audit` against 1,246 RustSec advisories: **0 vulnerabilities across 52
crates** (exit 0). Six direct dependencies — `serde`, `serde_json`,
`thiserror`, `clap`, `blake3`, `lz4_flex` — and no build scripts that fetch.
Fifty-two is small enough to be a genuine control rather than a statistic.

Two workspace dependency *declarations*, `rayon` and `memmap2`, were used by no
source file. Worth correcting one thing I said while finding them: these were
**not** attack surface. A `[workspace.dependencies]` entry that no member crate
lists is never resolved — neither appears in `Cargo.lock`, and the audit's 52
crates never included them. They were dead declarations, and removing them is
hygiene, not remediation.

`deny.toml` now pins the policy: an allow-list of exactly the licences in the
tree, `wildcards = "deny"`, `unknown-registry = "deny"`, `yanked = "deny"`.
`cargo deny check` passes all four checks with no warnings. This addresses
CMMC CM.L2-3.4.2 (security configuration enforcement) and supply-chain concerns
mapped to ATT&CK T1195.001 (compromise software dependencies).

The licence list is deliberately exact rather than a generous superset, so a new
licence entering the tree is a decision someone makes in a diff.

### 4. BLAKE3 is not a tamper seal, and is not FIPS-approved — documented, open

`iron-store` uses unkeyed BLAKE3 for content addressing and corruption
detection. Two separate points, often conflated:

- **Not FIPS-approved.** FIPS 180-4 (SHA-2) and FIPS 202 (SHA-3) are; BLAKE3 is
  not, and there is no validated module here in any case. A deployment under a
  FIPS 140-3 obligation cannot count these digests toward an integrity control.
- **Unkeyed, therefore not authentication.** It detects that a blob changed. It
  does not detect *who* changed it, and an attacker who can rewrite a blob can
  rewrite its digest. Against ATT&CK T1565.001 (stored data manipulation) this
  is not a control at all. FIPS 198-1 HMAC, or a signature, is what that threat
  wants.

Not changed. Switching hash functions rewrites every stored address, and the
right time to do that is when a deployment actually carries the obligation —
picking SHA-256 now, on the chance someone later needs it, would trade a
measured speed advantage for a requirement nobody has. What was missing was
anyone *saying* so; `SECURITY.md` now does, in terms an integrator can act on.

### 5. `working_dir` was a default, not a jail — fixed

`World::working_dir` read as containment and provided none:

```rust
fn resolve_path(&self, path: &str) -> PathBuf {
    match &self.working_dir {
        Some(dir) => dir.join(path),
        None => PathBuf::from(path),
    }
}
```

`Path::join` **discards the base entirely** when the argument is absolute, and
nothing normalises `..`. An agent asking to export to `C:\Windows\System32\...`
or `../../.ssh/authorized_keys` was resolved to exactly that, from the five
operations that name a file — `import`, `export`, the two encoding writers, and
the tiled IGX export. All five go through this one function, which is what made
the fix small.

CWE-22. Under CMMC this is AC.L1-3.1.1 and AC.L2-3.1.3 — the boundary an
operator would assume exists.

Now a jail by default, with an explicit opt-out. `resolve_path` walks the
components itself: `.` is dropped, `..` pops and is **refused** when there is
nothing left to pop, and a root or drive prefix is refused by name rather than
silently swallowing the base. A caller that genuinely means to write anywhere —
a local CLI run, where the filesystem is already the user's own — sets
`allow_paths_outside_working_dir`, which is off unless someone types it.

The normalisation is lexical rather than `canonicalize`, because most of these
paths are being *written* and do not exist yet, and `canonicalize` fails on
exactly the case that matters. The known gap is symlinks: a link already inside
the working directory can still point outside it. This contains a caller naming
a path, not an attacker who can already create links in the operator's
directory, and the doc comment on `resolve_path` says so rather than leaving the
next reader to assume otherwise.

Nothing in the workspace or the plugins currently sets `working_dir`, so the
boundary is inert for every existing caller and this breaks none of them. That
is worth stating rather than assuming: the concern with jailing by default was
that it would refuse absolute paths someone was passing on purpose, and there is
no such caller to refuse. The control engages the moment an operator opts into a
working directory, which is exactly when they meant to draw a boundary.

Five tests hold the boundary: an absolute path refused, `../../etc` refused,
ordinary paths still resolving under the base (including a `..` that stays
inside), the opt-out working, and no working directory meaning no boundary to
enforce.

### 6. The lint gate was looser than it looked — fixed

The project verified with plain `cargo clippy`, which passed. Run as
`cargo clippy --workspace --all-targets -- -D warnings` it did not: twenty-six
warnings across `iron-ops`, `iron-formats`, `iron-agent` and two benchmark
examples, all of them printed by the standing gate and walked past.

None were security defects, which is why this is a finding about the *gate*
rather than about any of them. A lint that warns and is ignored enforces
nothing, and the gap only becomes visible when somebody tightens it.

`cargo clippy --all-targets -- -D warnings` now passes with nothing suppressed
workspace-wide. Most were `cargo clippy --fix` applying its own suggestions;
three were parentheses that `--fix` itself introduced. Two were judged rather
than applied: `repair.rs` and `subdivide.rs` keep a range loop under a
`#[allow(clippy::needless_range_loop)]` that says why in a comment — in both the
index is the subject, addressing several containers and, in `subdivide`, one
that has already grown past the range being walked. Silencing a lint with a
written reason is a decision; silencing it to get quiet is not.

One fix was more than cosmetic. Two benchmark examples wrapped a unit-returning
call in `std::hint::black_box`, which reads as a guard against the optimiser and
is not one — `black_box(())` hides nothing. The real guard was already inside
each closure, on the value that matters. Given how much of this project's
recent work rests on its benchmark numbers, a decorative `black_box` is worth
removing rather than leaving to be trusted.

### 7. Binary readers were not fuzzed — fixed

glTF, STEP, DXF and IGX parse attacker-controlled binary and had no fuzz target.
Finding 1 was found by reading, which is not a method that scales.

`fuzz/` now carries two `cargo-fuzz` targets (nightly, libFuzzer, and on Windows
AddressSanitizer by default):

- **`read_detected`** — arbitrary bytes into `Registry::read`, which sniffs the
  format and dispatches. The real front door, reachable by opening a file.
- **`read_as_format`** — the format chosen from the input, calling
  `Registry::read_as` and skipping detection. Without it a parser behind a
  strict magic-number check is nearly unreachable by random input and the
  fuzzer spends its budget guessing headers. It is not a synthetic entry point:
  `read_as` is public, the CLI exposes it as a format override, and a user who
  picks the wrong entry in an importer dialog lands there.

Both cover all fourteen formats. The format list in `read_as_format` has no
wildcard arm, so a format added to `Format` without a line there fails to
compile rather than going quietly unfuzzed.

The success condition is only that a call *returns*: an `Err` is correct, and
the targets ignore which answer comes back. A panic, an abort, or a hang is the
finding. `overflow-checks` is on despite the release profile, because a size
computed by wrapping arithmetic is how a bounds check gets skipped, and a
fuzzer that let it wrap silently would walk past the bug.

**It found three bugs — the first in under three minutes, and one more each
time the harness was improved.** See findings 8, 9 and 10. That is the case for
this control, made better than any argument could: the first thing anyone ever
ran against these readers produced an uncatchable abort from twenty-six bytes;
re-running after that fix found an arithmetic overflow underneath it; and
seeding the corpus found a third in a parser the earlier runs had barely
entered.

Measured, each after the fixes it prompted, with no panic, abort or hang:

| Target | Corpus | Executions | Duration | Coverage |
|---|---|---|---|---|
| `read_detected` | none | 631,142 | 301 s | 2,368 |
| `read_as_format` | none | 168,291 | 301 s | 1,774 |
| `read_detected` | 68 seeds | 66,570 | 421 s | 5,786 |
| `read_detected` | seeded, grown | 178,463 | 1,801 s | 6,162 |
| `read_as_format` | seeded, minimised | 273,697 | 301 s | 2,445 |
| `read_named` | 68 seeds | 218,438 | 301 s | — |

The half-hour `read_detected` run is the longest so far and found nothing, which
is the first result here that is worth anything as reassurance rather than as a
bug report.

One operational trap came out of it, recorded in `fuzz/README.md` because it
mimics a finding convincingly. With a corpus left to grow to about 4,000
entries, `cargo fuzz run` began exiting **1 immediately after `INITED` with no
output at all** — no panic, no sanitizer report, no artifact, no `Done` line.
That looks exactly like a crash whose message was lost. It is not one: replaying
all 3,997 entries with `-runs=0` passed clean, the same target against a fresh
empty corpus ran 377,705 executions and exited 0, and after `cargo fuzz cmin`
cut the corpus to 1,692 a full run completed normally. The cause is not
isolated; the reproduction and the remedy are. Minimising between long runs is
now part of the documented procedure.

Read those together rather than as a ranking. The seeded run does an order of
magnitude fewer executions and is worth far more: each one carries a real file
through a real parser instead of dying at a magic-number check, and coverage
lands at more than twice the unseeded figure. Executions per second is the
metric that flatters a fuzzer doing nothing. `read_as_format` is slower per
execution for the same reason — it reaches parsers detection would have turned
away at the first byte, which is why it exists.

Those two runs were unseeded, which understates and overstates different things.
`cargo run -p iron-formats --example write_seeds` now writes a corpus from the
project's own exporters — 68 files, every writable format across four documents
(triangles, quads, an open surface with no volume, a point cloud), so the
writers' branches are all represented. IGX goes through its path-based writer,
deliberately: it cannot be written any other way, and it is the format finding 8
was in, so a corpus that skipped it would omit the one parser with a known bomb.

The tool checks its tally against the distinct names it wrote. The first version
reported 68 seeds into a directory holding 58, because `StlAscii` and
`StlBinary` both claim `.stl` and overwrote each other, as did the two PLY
variants — a tally kept by the loop doing the writing cannot catch that.

The first attempt at the check was itself wrong in a way worth recording:
it compared the tally against the number of files in the directory, which is
only the same number when the directory starts empty. Corpora are normally
re-seeded after libFuzzer has grown them — 906 entries for one target here,
2,870 for the other — so the guard reported a collision that was not there and
failed on the ordinary case. It had been written against the situation in front
of me, a directory I had just deleted, and not against the one it would meet.

Coverage is measured now, which this section previously listed as missing.
`cargo fuzz coverage` with `llvm-cov report` gives line coverage per parser, and
doing it immediately produced finding 11 — a third of the OBJ importer had never
executed under any target. It also shows the three targets are complementary
rather than ranked: `read_detected` reaches STEP and USDA best, `read_as_format`
reaches point clouds best, `read_named` reaches OBJ at all. `fuzz/README.md`
carries the table.

`postprocess.rs` sits at 0% under all three. That is honest rather than
alarming — no post-processing step is enabled by a default `ImportContext`, so
nothing in the harness calls it — but it is a real hole, and closing it needs a
target that varies the import options rather than the bytes. Not written.

What this still does **not** amount to: a local run of minutes is a smoke test,
not assurance. There are no continuous runs, no CI, and no coverage measurement.
What can honestly be said is that the harness exists, runs, found two real
defects immediately, and found nothing further in the time it was given —
recorded with the actual run lengths rather than as "fuzzed".

### 8. The IGX container had the same allocation bomb — fixed

`IgxReader::open` read an eight-byte manifest length from the file and passed it
to `vec![0u8; manifest_len]`. A twenty-six byte archive requested
**0x3b00000000000000 bytes — about 4.2 exabytes** — and `vec!` aborts rather
than returning an error when it cannot allocate, so this is the same
uncatchable process death as finding 1, with the same reach: the CLI, the MCP
server, the C ABI and all six plugin hosts.

CWE-789 and CWE-400 again; ATT&CK T1204.002 into T1499.001 again.

Why `847d376` missed it: that fix introduced `format::reserve_for` and applied
it across `iron-formats`, and this reader is not in `iron-formats`. IGX is a
container, so its parsing lives in `iron-store` and was never in the set being
audited. A fix applied "uniformly" across a crate is uniform across that crate
and nowhere else, which is a good argument for a tool that does not know where
the crate boundaries are.

Fixed with the same rule stated at the new site: a manifest cannot be longer
than the bytes actually remaining in the file, so the bound comes from the input
rather than from the file's assertion about itself. The `8 + 4 + 8` header
arithmetic that appeared twice is now a named `HEADER_LEN`.

The regression test carries the fuzzer's twenty-six bytes verbatim and the
measured AddressSanitizer message, so the reason the check exists outlives this
commit.

### 9. An OFF header could overflow the arithmetic that bounds it — fixed

Found by re-running the fuzzer after finding 8 was fixed, which is the argument
for re-running it rather than ticking it off:

```text
panicked at off.rs:164: attempt to multiply with overflow
```

`infer_vertex_extras` works out whether each vertex row carries extra columns
(normals, colour) by comparing token counts. Both counts come from the header,
and it multiplied them: `face_count * 4`, `vertex_count * 3`.

The panic is the *lucky* outcome, and only occurs where overflow checks are on —
a debug build, or this fuzz profile, where they are deliberately enabled. In an
ordinary release build the product wraps instead: `minimum_faces` becomes small,
the `remaining < needed` guard that exists to reject an impossible claim passes,
and the subtraction after it wraps in turn. **A bounds check that computes its
bound by wrapping is not a bounds check.** The `(1..=4)` plausibility test
downstream happens to contain the damage here, which makes this a latent defect
rather than an exploitable one — but it is latent by luck, not by design.

Now saturating throughout, so an impossible claim fails the guard rather than
sailing through it. Two tests: one driving the counts past `usize::MAX / 2` in
three combinations, and one checking the inference still returns 3 for a real
file — otherwise the first test would be satisfied by a function that always
returned zero.

This is also the vindication of a decision made when writing the harness. Had
the fuzz profile not turned `overflow-checks` on against the release default,
this would have wrapped silently and the fuzzer would have walked straight past
it.

### 10. USDA summed file-supplied face counts in `u32` — fixed

Found on the *first seeded run*, which is the argument for seeding the corpus
rather than only building the harness:

```text
panicked at core/src/iter/traits/accum.rs: attempt to add with overflow
```

`faceVertexCounts` is read from the file and summed to check it agrees with the
number of indices. The sum was a `u32`. Seeding pushed coverage from 2,368
features to 5,229 — more than double — and random bytes had simply never
reached this deep into a USDA document before.

Same shape as finding 9, and the same reason it matters beyond the panic: where
overflow checks are off the total wraps, and **a wrapped total can equal
`indices.len()`**. The check that exists to catch a header disagreeing with its
body would then pass a mesh whose counts are nonsense. Now summed as `u64`,
which cannot overflow in turn because the number of entries is bounded by the
file length.

Underneath it, a second defect in the same two lines: `parse_ints` returns
`i64` and the result was cast with `as u32`, which wraps. A `faceVertexCount` of
`-1` became 4,294,967,295 and was then reported back in an error message as a
count the file never contained. Both fields now go through `non_negative`, which
refuses the value and quotes what was actually there. Its test asserts the
message contains `-1` *and* does not contain `4294967295` — a fix that merely
moved the wrapped number somewhere else would pass a weaker test.

### 11. Two public APIs disagreed about the same file — fixed

Found by measuring fuzz coverage, which is a different way of finding things
than reading or fuzzing and worth distinguishing. Nothing crashed. The numbers
just looked wrong: `obj.rs` sat at **1.4% line coverage** under `read_detected`
while `ply.rs` and `off.rs` were at 77% and 80%.

The cause is that OBJ carries no signature, so detection can only identify it
from the extension — and `ImportContext::for_path` kept the file *stem*, while
`Registry::read` built its detection hint from that. The extension had been
thrown away before detection ever ran. Measured:

```text
read_path("model.obj")             -> detected Obj
for_path("model.obj") + read(bytes) -> ERROR: no recognised signature and
                                       no extension to fall back on
```

Same bytes, same filename, two public APIs, different answers. No caller in this
repository hits the combination — everything goes through `read_path` — so this
is a latent trap for an integrator using the byte API, which is exactly what a
plugin holding a host's in-memory buffer would do. Severity is low; that it went
unnoticed is the interesting part, because a third of an importer had never
executed and no test had ever said so.

`ImportContext` now carries `file_name` alongside `name`. They are separate
because they want different things from the same path: `name` is what the
imported object gets called and nobody wants a mesh called `bracket.obj`, while
detection is helpless without the extension. The regression test asserts the two
APIs agree, rather than asserting either one alone.

A third fuzz target, `read_named`, supplies a filename so the normal case — the
CLI, the plugins and the MCP server all arrive with a path — is actually fuzzed.
It took `obj.rs` from 1.4% to **48.9%** in one five-minute run, and it exercises
the disagreement path where the bytes say one format and the name says another.

### 12. PLY indexed one column by another's length — fixed

A PLY element declares its own schema, and the reader collects each property
into a column addressed **by name**. Nothing stopped an element from declaring
the same name twice — and when it did, every declaration after the first wrote
into the *same* column. `x` declared twice collected two values per row while
`y` and `z` collected one each. The positions loop then ran `0..x.len()` and
indexed all three:

```text
panicked at ply.rs:470: index out of bounds: the len is 8 but the index is 8
```

A panic reachable from a file is a host crash. `catch_unwind` in `iron-ffi`
converts it to an error at the C boundary and nowhere else, so a Rust host dies.
CWE-125 in shape, though Rust's bounds check turns a read out of bounds into a
crash rather than a disclosure.

Fixed at the declaration, where the file is actually wrong: an element may not
declare two properties with the same name, and the error says why the second
would have overwritten the first. The length check added in `read` stays as a
backstop, with a comment saying that is what it is.

Two things about how this was found are worth more than the bug.

**It came from the target written to fuzz something else.**
`postprocess_imported` exists to reach `postprocess.rs`, which sat at 0%
coverage under all three reader targets. It found a defect in a *parser* on its
first run — one that `read_detected`, `read_as_format` and `read_named` had
collectively been over for tens of minutes. A new target brings a new corpus and
a different path into the same code, and that is worth something independent of
what it was aimed at.

**My first reproduction was wrong.** I assumed a truncated row would leave the
columns ragged, wrote that test, and it failed — caught by an existing check
several steps earlier, which had been doing its job all along. The duplicate
declaration is a different mechanism entirely. Guessing the input from the
symptom and writing the test from the guess would have produced a passing test
that never exercised the defect.

### 13. An LZ4 block named its own allocation — fixed

`Compression::decode` calls `lz4_flex::decompress_size_prepended`, which reads
the uncompressed length from a **four-byte prefix inside the data** and passes
it to `Vec::with_capacity`. Measured by the `store_decode` fuzz target from an
eight-byte input:

```text
ERROR: libFuzzer: out-of-memory (malloc(3318351419))
```

3.3 GB, named by the file. Same shape as findings 1 and 8 — a size the input
asserts about itself, driving an allocation — in the third crate it appears in.

CWE-789 and CWE-409 (decompression bomb). Reachable through `IgxReader`, so
through every host that opens an archive.

Bounded by an absolute ceiling of 256 MiB per block rather than by a compression
ratio. A tile defaults to 8,192 faces, whose positions come to roughly 600 KB,
so the limit is some four hundred times the largest block this engine writes. A
ratio bound was considered and rejected: LZ4's worst-case expansion is far
larger than the 255:1 usually quoted, because a short match sequence can copy
tens of kilobytes, so a ratio safe enough to stop this would reject legitimate
data. An absolute cap needs no such argument. Three tests pin it — the bomb, an
ordinary block still round-tripping, and the ceiling being inclusive.

**How this was nearly missed is the part worth keeping.** Before writing the
target I probed the same call by hand, timing it against declared sizes from
1 MB to 4 GB. The times were 30µs, 51µs, 58µs — flat across a four-thousand-fold
range — and I concluded it did not eagerly allocate. That was wrong. Windows
reserves the pages without committing them, so the clock sees nothing; only an
allocator that counts the request sees it. I had written the conclusion into a
source comment before the fuzzer contradicted it.

The general form: a timing probe answers "did this take long", not "did this
ask for memory", and those come apart exactly where it matters. Coverage said
`codec.rs` was at 0% under every existing target, which is why the target was
written at all — the measurement was right even where my reasoning about it was
not.

### 14. The pattern, and the sweep it finally prompted

Three findings — 1, 8 and 13 — are the same defect in three crates: **a size the
input asserts about itself, handed to an allocator.** Each was found by a
different tool reaching a different place, and each fix was applied where it was
found. `847d376` said `reserve_for` had been applied "uniformly"; uniformly meant
`iron-formats`, and the defect was also in `iron-store`, twice.

Waiting for a fourth tool to find the fourth instance is not a strategy. So
every allocation in the workspace whose size is not a compile-time constant was
reviewed by hand: 63 `with_capacity` sites and 60 `vec![_; n]` sites, filtered to
those not sized from an existing collection's length, then each remaining one
traced to where its size comes from.

**One more defect, in glTF.** An accessor with no `bufferView` reads as zeros —
the specification defines this, and exporters rely on it. Every other accessor is
checked against `buffer.len()` before anything is allocated, because the bytes
have to exist somewhere. A view-less accessor has no buffer to check against, so
its count stood alone. Measured:

```text
231-byte file, accessor declaring 500,000,000 VEC3 elements, no bufferView
before: 132 seconds, then refused for an unrelated reason
after:  837 microseconds, refused for the actual reason
```

Worse in shape than the other three: the zero-fill is `vec![vec![0.0; n]; count]`
— a separate heap allocation per element, half a billion of them. Now capped at
2^24, matching the ceilings `iron-encode` already uses. Two tests: the bomb,
refused in under five seconds rather than merely eventually, and an ordinary
three-element view-less accessor still reading as zeros.

**Everything else checked out**, which is worth stating as a result rather than
leaving as silence:

| Site | Why it is safe |
|---|---|
| `stl.rs` binary triangle count | compares `bytes.len()` against the declared size first — it always did |
| `gltf.rs` buffered accessors | `needed > buffer.len()` before allocating |
| `gltf.rs` `write_glb` | a writer, sized from data we produced |
| `ply.rs` vertex attributes | sized from positions already parsed |
| `codec.rs` positions/indices | `bytes.len() / stride` — derived from the input |
| `iron-geom`, `iron-ops` | sized from meshes already in memory |
| `iron-ontology` generator | sized from the schema, not from a file |

The general rule, now stated in one place: **an allocation may be sized by the
input, never by the input's claim about itself.** Where a file genuinely carries
the data, compare against what is present. Where it does not — a zero-filled
accessor, a decompressed block — there is nothing to compare against, and the
bound has to be an absolute ceiling with its reasoning written down.

### 15. The other two classes, swept the same way

Findings 9 and 10 were arithmetic overflow on file-supplied values; finding 12
was indexing one array by another's length. Having swept the allocation class in
finding 14, the same was done for these two rather than waiting.

**Arithmetic.** Multiplications on parsed counts across `iron-formats` and
`iron-store` came to one site not already saturating: binary STL's
`BINARY_HEADER + 4 + count * BINARY_TRIANGLE`, the very check that bounds the
triangle count against the file length. On a 64-bit target it cannot overflow —
`u32::MAX * 50` is about 2.1e11 and fits — so this is **not** a live defect here.
It is a live defect on a 32-bit one, where the product wraps, `bytes.len() <
expected` then passes, and the loop indexes past the end of the file.
`iron-ffi` is a C ABI whose word size the host chooses, so "we only build
64-bit" is not a property of this code. Now saturating, which costs nothing on
the platforms that were already safe.

**Indexing.** File-supplied indices are bounded by `Mesh::validate`, which
refuses an index past the vertex count. The question is therefore not whether
the check exists but whether every reader calls it — and one did not.
`igx.rs` had **zero** `validate()` calls where every other importer had at least
one, and `Document::add_mesh_node` does not validate on their behalf. An `.igx`
is this engine's own format, which is exactly why the omission was easy to miss:
a file being ours says nothing about who wrote the copy being opened.

The consequence was measured on a mesh whose index points past its vertices:

```text
panicked at mesh.rs:144: index out of bounds: the len is 3 but the index is 99
```

**What is not established**, stated rather than glossed: a hostile archive
carrying such an index was not constructed. The public writer refuses that mesh
before writing — which is how the panic above was observed — so demonstrating
the hole end to end would mean hand-assembling the container, and that was not
done. What is established is that the guard every other importer applies was
absent here, that the guard now runs, and that a valid archive still round-trips
past it. The reader-side fix is one line and the argument for it does not depend
on the demonstration.

Three classes swept, three more defects, none of them found by five fuzz targets
over tens of minutes. Fuzzing and reading find different things: mutation is
poor at *absence* — a missing `bufferView`, a missing `validate()` — and reading
is poor at the arithmetic interactions fuzzing walks straight into.

### 16. A glTF node cycle overflowed the stack — fixed

Found on 16 November 2026, while bringing the glTF reader up to the full 2.0
specification. Not by a fuzzer: by reading the node walk, which recursed into
`children` with no record of where it had been.

```json
{"asset":{"version":"2.0"},"scene":0,"scenes":[{"nodes":[0]}],
 "nodes":[{"name":"a","children":[1]},{"name":"b","children":[0]}]}
```

120 bytes. Measured on the release CLI:

    thread 'main' has overflowed its stack

This is worse in kind than the panics in earlier findings. `iron-ffi` wraps
every call in `catch_unwind`, so a panic reaching a plugin becomes an error the
host can show. A stack overflow is not a panic; it cannot be caught, and it
ends the process — which, through a plugin, is Blender, Unreal or FreeCAD, with
whatever the user had not saved. T1499.004 (application or system
exploitation), CWE-674.

The walk is now iterative over an explicit stack, with a visited set. A node
reached a second time — a cycle, or a node listed under two parents, which the
specification forbids — is skipped and counted in the provenance, which turns
either into a valid forest. Depth is capped at 1,024: an *acyclic* chain a
hundred thousand nodes deep is cheap to write, and every later
`Scene::world_transform` walks to the root, so it would make each operation on
the scene quadratic in the file. A related defect fell out of the same reading:
a file with no `scenes` had every node treated as a root, so each child was
placed twice. Tests hold all three: the cycle, the depth limit at and past
1,024, and the unclaimed-root rule.

### 17. A file's own references could reach outside its directory — fixed

`ImportContext::sidecar` resolved a name *from inside the file* — a glTF buffer
URI, an OBJ `mtllib` — with `base_dir.join(name)`. Finding 5 already recorded
what `Path::join` does with an absolute argument, and fixed it for the paths an
agent names. It did not reach the paths the *file* names.

Measured, with a glTF whose buffer URI was `../outside.txt`:

    $ iron convert escape.gltf leaked.obj
    v 115 101 99
    v 114 101 116

`s`, `e`, `c`, `r`, `e`, `t`: the file beside the model's directory, read in as a
`u8` position accessor and written back out as vertex coordinates. An absolute
URI worked the same way. The exposure is any file the process can read,
delivered to whoever receives the converted model — the shape of a pipeline that
converts uploaded assets. T1005 (data from local system), CWE-22.

`sidecar` and `write_sidecar` now accept only plain relative names: any root,
drive prefix or `..` component is refused, with a message saying the name came
from the file and the file may not be trusted. That is stricter than the
specification, which allows `..` in a relative URI, and it refuses one
legitimate layout — a texture folder shared between sibling models — which is
the right trade for a reference whose author is unknown. One test covers
`../`, `sub/../../`, an absolute path and the empty name, that ordinary and
nested names still resolve, and that writing is held to the same boundary.

### 18. A `%` before a multi-byte character panicked the glTF reader — fixed

`percent_decode` sliced the URI with `&text[i + 1..i + 3]`, a byte range on a
`str`. When the character after `%` is multi-byte, the slice ends inside it:

    $ iron info pct.gltf        # buffer uri "%aé.bin", 70 bytes
    end byte index 3 is not a char boundary; it is inside 'é'
    exit 101

Contained by `catch_unwind` at the C ABI, so a plugin host saw an error rather
than a crash; the CLI and any direct Rust caller saw a panic. The decoder now
works on bytes. Neither this nor finding 16 was reached by the fuzz targets,
for the reason finding 15 gave: mutation rarely produces a structure — a second
node naming the first, a `%` followed by a valid UTF-8 sequence inside a JSON
string — that reading finds immediately.

That is also why the glTF work added a sixth target, `gltf_round_trip`, which
reads, writes back in both containers and reads again, asserting that anything
the reader accepts the writer can write and that no triangle or point is lost on
the way.

### 19. STEP: a nesting stack overflow, and a quadratic rebuild — fixed

Found on 16 November 2026 by an audit of the STEP reader with crafted inputs,
run against the release CLI. Two of the defects found are denial of service; the
others (below) are correctness.

**Stack overflow.** `parse_list` recursed once per `(`, with no limit.

```
ISO-10303-21;DATA;#1=X(((((((((( ... 200,000 of them
```

About 200 KB. Measured: `thread 'main' has overflowed its stack`, and the
process ends. As in finding 16 this is not a panic, so `catch_unwind` at the C
ABI does not help, and through a plugin it takes the host down with it. T1499.004,
CWE-674. Expected: an error. Nesting is now capped at 64 levels, and past that
the parse fails with the line number. Real AP203/AP214/AP242 data nests lists
about four deep. The test builds the input in memory and runs on an ordinary test
thread stack, so a regression aborts the test process rather than passing.

**Quadratic rebuild.** `read_faceted_breps` rebuilt a shell once per
`FACETED_BREP` naming it. N solids over one shell of M faces cost N x M: a 208 KB
file produced 9,003,000 faces and took about two minutes. T1499, CWE-407. A
`FACETED_BREP` has no placement of its own, so several naming the same shell are
the same solid in the same place; the shell is now built once, the number
skipped is recorded in the provenance, and work is linear in the input. (The
alternative, several nodes instancing one mesh, was rejected: every exporter
flattens the scene, so the N x M faces would simply move to the writer.) What is
*not* established is that no other N x M path exists in the reader: `read_brep`
keys everything on entity id and was read for this, not exercised with a
crafted file.

Five correctness defects came out of the same reading, each with a test:

- Complex instances, `#9=(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.));`
  — how exporters normally write units — were not parsed past the first
  group, so such a file read as unitless. `Entity::parts` now holds every
  sub-entity, and `length_unit` prefers the unit the
  `GLOBAL_UNIT_ASSIGNED_CONTEXT` references over the first one in the file.
- `contains("METRE")` took `SQUARE_METRE` or `CUBIC_METRE` for a length. The name
  must now be exactly `METRE`, and an unknown prefix is no unit rather than metres.
- The writer declared `SI_UNIT($,.METRE.)` for every unit but mm, cm and km while
  writing coordinates unconverted, so inch, foot and micrometre documents were
  mislabelled by 25.4, 304.8 and 1,000,000. It now writes the document's own
  unit (an SI prefix, or an AP214 `CONVERSION_BASED_UNIT` against metres) and a
  context naming it; a unitless document declares none. Every unit round-trips.
- Names were written as `'{name}'`, so an apostrophe ended the string early and
  corrupted the file. `'` and `\` are now escaped, and the reader unescapes `\\`.
- `/* comments */` inside an argument list were not skipped.

Not done: `\X2\`-style control directives in strings are still passed through
undecoded, and non-ASCII text in strings is read byte-by-byte as Latin-1.

### 20. USDA prim nesting overflowed the stack — fixed

Found on 16 November 2026 by an audit of the USDA and DXF readers, confirmed
with the `iron` CLI. `prims` recursed once per nested `def`:

```text
#usda 1.0
def Xform "a" {
def Xform "a" {
... 5,000 times
```

About 80 KB. Measured on the CLI:

    thread 'main' has overflowed its stack

The same class as finding 16: not a panic, so neither `catch_unwind` nor the
FFI wrapper can contain it, and a plugin host (Blender, Unreal, FreeCAD) is
ended with whatever the user had not saved. CWE-674, T1499.004. Each level also
copied its whole body into a new `String`, so memory grew as
`O(size * depth)` before the stack gave out.

The scan is now one linear pass over an explicit, heap-allocated stack, and
prim bodies are byte ranges into the text rather than copies. The same pass
ignores braces inside strings and comments and skips a prim's `( ... )`
metadata, which fixed a neighbouring defect where a prim with a `customData`
dictionary took that dictionary for its body and the mesh vanished. A test nests
5,000 prims on an ordinary test-thread stack and expects the mesh at the bottom.

### 21. IGX buffer references were trusted — fixed

Finding 8 bounded the *manifest* length by the file. The buffer references the
manifest contains, in the same reader, were still taken at their word. Three
defects in `IgxReader::read_buffer`, each reached from a structurally valid
archive:

- **Length.** `vec![0u8; reference.length as usize]` with a length of 2^60.
  Measured, from a 1 KB archive:

      memory allocation of 1152921504606846976 bytes failed

  An allocation failure is an `abort`, which `catch_unwind` at the C ABI cannot
  intercept — the same outcome as finding 8, one level deeper. CWE-789.
- **Offset.** `payload_start + reference.offset` was unchecked. An offset of
  2^64-5 wrapped in a release build to a position inside the manifest and
  decoded its JSON as indices: a silent misread, and a panic in debug. CWE-190.
  (An offset cannot precede the payload — it is unsigned and added to the
  payload's start — so "overlapping the manifest" is exactly the wrap case.)
- **Hash.** The id of a buffer is the BLAKE3 of its *decoded* bytes, and was
  checked only by `verify()`, which no read path calls. A payload byte altered
  under an unchanged manifest loaded as different geometry with no error.
  CWE-345. Finding 4 stands: BLAKE3 here is an integrity check, not a seal
  against an attacker who can also rewrite the manifest.

Every reference is now checked as `payload_start + offset + length`, each sum
checked, against the file's length before anything is allocated or read, and
the decoded bytes are hashed against the reference id on every read. Each
failure is a `corrupt_chunk` error naming the buffer.

Found by the same auditor pass that produced the points and staging fixes in
this commit. The `.igx` importer also no longer stages its input to
`irongeom-import-{pid}-{len}.igx` in the shared temp directory — a name that
two same-size imports in one process share, and that a local user can plant in
advance. `IgxReader::from_bytes` reads from memory instead.

Four regression tests, one per symptom. Before the fix three fail by assertion
and the 2^60 case aborts the test binary, which is itself the evidence.

## Framework summary

| Framework | Status |
|---|---|
| CVE / RustSec | 0 advisories, 52 crates. Now enforced by `cargo deny`. |
| MITRE ATT&CK | T1204.002 + T1499.001 closed (findings 1, 8, 9, 10, 12, 13 and 14). T1499.004 closed (findings 16 and 18). T1005 closed for file-supplied references (finding 17). T1195.001 addressed (finding 3). T1565.001 documented, uncontrolled (finding 4). |
| NIST FIPS | Not FIPS-validated and does not claim to be. The one cryptographic primitive is named, with its limits, in `SECURITY.md`. |
| CMMC 2.0 | CM.L2-3.4.2, IR.L2-3.6.1 and AC.L1-3.1.1 / AC.L2-3.1.3 addressed. The access-control and audit families are largely N/A to a library with no users, sessions, or network surface — an integrator inherits them, they are not satisfied here. |

## What changed

- The glTF reader builds the node graph iteratively, skips a node reached twice,
  and caps depth at 1,024 (finding 16).
- `ImportContext::sidecar` and `ExportContext::write_sidecar` accept only plain
  relative names (finding 17).
- `percent_decode` works on bytes (finding 18), and a sixth fuzz target,
  `gltf_round_trip`, holds the writer to what the reader accepts.
- `IgxReader::open` bounds its manifest reservation by the file, with a
  regression test carrying the fuzzer's input (finding 8).
- `off::infer_vertex_extras` is saturating, so a header count cannot wrap the
  guard that is meant to reject it (finding 9).
- `usda` sums face counts in `u64` and refuses negative ones by name rather
  than wrapping them (finding 10).
- `ImportContext::file_name` keeps the extension for detection, so the byte API
  and the path API agree about the same file (finding 11).
- Three more fuzz targets — `read_named`, `postprocess_imported` and
  `store_decode` — plus coverage measurement across them.
- `Compression::decode` refuses a block that claims to expand past 256 MiB,
  instead of letting the file name the allocation (finding 13).
- `gltf` bounds a view-less accessor's element count, and every input-sized
  allocation in the workspace has now been reviewed by hand (finding 14).
- Binary STL's size check is saturating, and the IGX reader validates the mesh
  it produces as every other importer does (finding 15).
- `ply` refuses an element that declares one property name twice, instead of
  indexing one column by another's length (finding 12).
- `write_seeds` builds a fuzz corpus from the project's own exporters, and
  checks its tally against the distinct names it wrote so a collision cannot
  pass unnoticed.
- `fuzz/` — two `cargo-fuzz` targets over all fourteen formats, and a README
  covering the Windows ASan runtime that otherwise looks like a broken target.
- `cargo clippy --all-targets -- -D warnings` passes workspace-wide.
- `#![forbid(unsafe_code)]` on the ten non-FFI crates.
- `GeometryWorld::resolve_path` contains paths within `working_dir`, with an
  explicit opt-out, and five tests holding the boundary.
- `SECURITY.md` — disclosure channel, scope, and the cryptography caveat.
- `deny.toml` — licence, source, wildcard and yanked-crate policy, all passing.
- Removed the unused `rayon` and `memmap2` workspace declarations.
- (Earlier, in `847d376`) `format::reserve_for` and three regression tests.

## What did not, and why

Finding 4 is the only one left open, and it is a deliberate deferral with its
reasoning recorded: the hash changes when a deployment actually carries the
obligation, not on the chance that one might.

What is genuinely unfinished is not a finding but a practice. The corpus is
seeded now and the longest run is half an hour rather than five minutes, which
is the difference between a smoke test and a weak assurance. It is still not
assurance. There is no coverage-guided stopping criterion, no continuous run,
no CI, and nothing executes any of it but a person who remembers to.

That last part is the one that matters. Every defect in findings 8, 9 and 10 was
found within minutes of *someone deciding to look*, and three of the four times
the harness was improved it produced another one. A control that only runs when
somebody remembers is the same shape of problem as the lint gate in finding 6,
and it failed the same way inside this very audit: the strict lint gate was
verified clean, a test was written afterwards that broke it, and the claim went
into a commit message unmeasured.

The local half of that is now done. `scripts/verify.sh` runs every gate in one
command — strict clippy, the test suite, `cargo deny`, and with `--full` the
slow conformance test, `cargo audit` and a sixty-second fuzz smoke — and
`scripts/hooks/pre-push` runs the fast set before anything leaves the machine.
The fast set takes about two minutes, which is the constraint that decides what
belongs in it.

Three properties of that hook matter more than its existence:

- It is **opt-in**, installed by `scripts/install-hooks.sh` rather than arriving
  with a clone. A hook that appears without being asked for is a hook people
  learn to bypass by reflex.
- It is **bypassable** with `git push --no-verify`, because a gate that cannot
  be bypassed gets bypassed permanently, by being deleted.
- It **reports every gate** rather than stopping at the first failure, since the
  second failure is often what explains the first.

Both paths were exercised rather than assumed: the gates pass in 123 seconds,
and against a stubbed failing `cargo` all three report FAIL and the hook exits
non-zero.

What remains is the part that cannot be done locally — running the gates on a
machine that is not the author's, which is what caught nothing for as long as
the Unreal plugin shipped unable to build. `.github/workflows/verify.yml` exists
for that and has never completed a run. The user has asked that CI be left
alone, so it stays a decision to take rather than an oversight to correct.
