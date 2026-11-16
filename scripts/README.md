# scripts

## `verify.sh` — every gate in one command

```sh
scripts/verify.sh          # what should pass before a push
scripts/verify.sh --full   # those, plus the slow ones
scripts/verify.sh --list   # what each mode runs, without running it
```

| Mode | Gate | What it catches |
|---|---|---|
| fast | `cargo clippy --all-targets -- -D warnings` | lints the loose gate used to print and walk past |
| fast | `cargo test --workspace` (minus the slow conformance test) | everything the suite covers |
| fast | `cargo deny check` | licences, unknown sources, wildcard versions, yanked crates |
| full | the conformance test over several seeds | the ontology against the engine, minutes not seconds |
| full | `cargo audit` | RustSec advisories; needs the network |
| full | 60 seconds of `read_detected` | that the fuzz harness still builds and runs |

Every stage runs even when an earlier one fails, and the summary lists all of
them with timings. Stopping at the first failure hides the second, and the
second is often what explains the first.

The fuzz stage skips itself, loudly, when nightly or `cargo-fuzz` is missing,
rather than failing a run on a machine that was never going to have them. Sixty
seconds is a smoke test and is not assurance — see [`fuzz/README.md`](../fuzz/README.md)
for what a real session looks like.

If `CARGO_TARGET_DIR` is unset and `E:` exists, it builds there. A tree this
size does not belong on the system drive, and a shared target directory means
every build queues behind whatever else is running.

## `install-hooks.sh` — make the gates run without being remembered

```sh
scripts/install-hooks.sh            # install
scripts/install-hooks.sh --remove   # take them out
```

Installs `scripts/hooks/pre-push`, which runs the fast gates and refuses the
push if one fails. `git push --no-verify` goes past it.

Three deliberate choices:

- **Opt-in.** Hooks are not tracked by git and cannot arrive with a clone, so
  this has to be run on purpose. That is the right default: a hook that appears
  without being asked for is a hook people learn to bypass by reflex.
- **Bypassable.** `--no-verify` exists because a gate that cannot be bypassed
  gets bypassed permanently, by being deleted.
- **It will not clobber.** An existing `pre-push` that differs is left alone
  with a message, because it may be doing something this script knows nothing
  about.

## `gltf_check.py` — the glTF writer, checked by something that is not the writer

```sh
python -I scripts/gltf_check.py out/*.glb out/*.gltf
```

Standard library only. Checks a file against the glTF 2.0 specification's
structural rules: every reference in range, top-level arrays non-empty, the node
graph a forest, buffer views inside their buffers, accessors inside their views
and aligned, `POSITION` bounds equal to the `f32` values actually stored,
attribute counts agreeing within a primitive, indices in range, `TEXCOORD_n` and
`COLOR_n` numbered without gaps, application attributes underscored, material
factors in range and their extensions declared, and the GLB container's length,
chunk order and padding.

It was written from the specification, not from `gltf.rs`, so that the two do
not share a misreading. It is a substitute for the Khronos glTF-Validator where
that cannot be installed, not a replacement for it: the Khronos validator checks
far more, and should be preferred when it is available.

Before trusting a clean result, it was shown to catch four planted errors — a
wrong `max`, a node made its own child, a dangling material index and a
`TEXCOORD` set with a gap — and it finds the empty `meshes` and `nodes` arrays
the previous writer produced for a document with nothing to place.

## Why these exist

The security audit's last finding was not a defect in the code. It was that
nothing ran the controls except a person who remembered to — and that failed
inside the audit itself. The strict lint gate was verified clean, a test written
afterwards broke it, and the claim reached a commit message unmeasured.

A gate you have to remember is not a gate. This is the local half of fixing
that; `.github/workflows/verify.yml` is the other half, and has never completed
a run.
