# Security Audit

Assessed 16 September 2026, against `847d376`, then re-checked after the
hardening this document describes. Frameworks: CVE/RustSec, MITRE ATT&CK,
NIST FIPS, CMMC 2.0.

The audit was asked for in two parts — *do we leak private data*, and *assess
against those four frameworks* — and the answers came out differently enough to
keep separate. The privacy answer is short. The framework answer turns on one
observation: **IronGeometry's threat model is not a network service's.** Nothing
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
STL had always done this; the fix is that check, named and applied uniformly.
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

### 6. The lint gate is looser than it looks — open

The project verifies with plain `cargo clippy`, which passes. Running it as
`cargo clippy -- -D warnings` does not: several crates carry
`needless_range_loop` and `assign_op_pattern` warnings that the default gate
prints and moves past.

None of these are security defects, and two were fixed in passing only because
they were the first ones encountered. It is listed here because the *gate* is
the control — a lint that warns and is ignored is not enforcing anything, and
the difference only becomes visible when someone tightens it. Tightening it is a
mechanical cleanup across the workspace and belongs in its own change, not in a
security commit where it would bury the parts that matter.

### 7. Binary readers are not fuzzed — open

glTF, STEP, DXF and IGX parse attacker-controlled binary and have no fuzz
target. Finding 1 was found by reading, which is not a method that scales; a
`cargo-fuzz` corpus over the four readers is the obvious next control, and the
one most likely to find the next finding 1. Not started.

## Framework summary

| Framework | Status |
|---|---|
| CVE / RustSec | 0 advisories, 52 crates. Now enforced by `cargo deny`. |
| MITRE ATT&CK | T1204.002 + T1499.001 closed (finding 1). T1195.001 addressed (finding 3). T1565.001 documented, uncontrolled (finding 4). |
| NIST FIPS | Not FIPS-validated and does not claim to be. The one cryptographic primitive is named, with its limits, in `SECURITY.md`. |
| CMMC 2.0 | CM.L2-3.4.2, IR.L2-3.6.1 and AC.L1-3.1.1 / AC.L2-3.1.3 addressed. The access-control and audit families are largely N/A to a library with no users, sessions, or network surface — an integrator inherits them, they are not satisfied here. |

## What changed

- `#![forbid(unsafe_code)]` on the ten non-FFI crates.
- `GeometryWorld::resolve_path` contains paths within `working_dir`, with an
  explicit opt-out, and five tests holding the boundary.
- `SECURITY.md` — disclosure channel, scope, and the cryptography caveat.
- `deny.toml` — licence, source, wildcard and yanked-crate policy, all passing.
- Removed the unused `rayon` and `memmap2` workspace declarations.
- (Earlier, in `847d376`) `format::reserve_for` and three regression tests.

## What did not, and why

Findings 4, 6 and 7 are open. Four is a deliberate deferral with its reasoning
recorded: the hash changes when a deployment actually carries the obligation,
not on the chance that one might. Six is a cleanup that would drown a security
commit. Seven is real work nobody has done yet, and is the most likely source of
the next finding like the first one.
