# Security Policy

IronGeometryConverter parses untrusted input by design. An importer's whole job is to
open a file someone else produced, and six plugin hosts, a C ABI, a CLI and an
MCP server all reach that code. The parsers are therefore the part of this
project most worth attacking, and the part we most want to hear about.

## Reporting a vulnerability

Report privately, through GitHub's private vulnerability reporting on this
repository (Security → Report a vulnerability). That opens a draft advisory
visible only to the maintainers.

Please do not open a public issue for a suspected vulnerability, and please do
not include live customer geometry in a reproducer — a minimised synthetic file
is both safer and easier to turn into a regression test.

A useful report carries:

- the input that triggers it, as small as you can make it;
- the entry point — CLI, MCP server, `iron-ffi`, or a named plugin host;
- what you observed, quoted: a panic message, an `abort`, a hang, a wrong
  answer, memory growth;
- the commit or release you tested.

We aim to acknowledge within three working days and to agree a disclosure
timeline with you in the first response. If you would like credit in the fix
commit and advisory, say so and tell us the name to use.

## What we consider a vulnerability

Anything that makes opening a file unsafe, and anything that lets a document
reach past the sandbox it was opened in:

- **Process termination from a parser.** A malformed file must produce an
  `Err`, never an `abort` and never an unwind that crosses the C ABI. Rust
  aborts on allocation failure and that cannot be caught, so a header-driven
  `with_capacity` — or `vec![0; n]` — is a denial of service. Every reservation
  must be bounded by what the input could actually hold, not by what the file
  says about itself: see `format::reserve_for` in `iron-formats`, and the
  manifest-length check in `iron-store`'s `IgxReader::open`.
- **Unbounded resource use** — memory or time — driven by a header field rather
  than by the bytes present. The rule the code follows: an allocation may be
  sized by the input, never by the input's *claim about itself*. Where the file
  carries the data, the size is checked against what is actually present; where
  it does not — a zero-filled glTF accessor, a compressed block — there is
  nothing to compare against and an absolute ceiling applies instead.
- **Memory unsafety.** All eleven crates except `iron-ffi` carry
  `#![forbid(unsafe_code)]`, so this reduces to the C ABI surface.
- **Path traversal** through any operation that names a file. With a
  `working_dir` set, a path must resolve inside it unless the caller has
  explicitly set `allow_paths_outside_working_dir`. The normalisation is
  lexical, so a symlink already inside the directory can still point out of it;
  a report showing any other escape is in scope.
- **Silently wrong geometry** where a file's own declarations disagree with its
  body and the disagreement is accepted rather than refused. A wrong answer a
  caller trusts is worse than a refusal.

## What we do not

- Resource use proportional to a file that genuinely is large. `MAX_SAMPLES`
  and `MAX_GRID_CELLS` bound the encoders; a caller who asks for a large mesh
  gets a large mesh.
- Findings that require the attacker to already control the process, the
  binary, or the machine.
- Missing hardening with no demonstrated impact. We will still read it, and it
  may become an issue; it will not become an advisory.

## Cryptography

`blake3` is used for content addressing and corruption detection in
`iron-store`, unkeyed. It is not a FIPS-approved algorithm and it is not an
authentication mechanism: it will tell you a blob changed, and it will not tell
you who changed it. Do not rely on it as a tamper seal. Deployments under a
FIPS 140-3 obligation should treat the store's digests as checksums and place
integrity controls at the storage layer.

## Supported versions

Pre-1.0. Fixes land on `master`; there are no maintained release branches yet.
