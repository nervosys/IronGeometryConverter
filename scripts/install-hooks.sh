#!/usr/bin/env bash
#
# Install the git hooks in scripts/hooks into this clone.
#
#   scripts/install-hooks.sh            install
#   scripts/install-hooks.sh --remove   take them out again
#
# Hooks are not tracked by git and cannot be installed by cloning, so this is
# opt-in by construction. That is the right default: a pre-push hook changes how
# someone's `git push` behaves, and doing that to a person without asking is how
# you teach them to reach for --no-verify by reflex.

set -u

REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
SOURCE="$REPO/scripts/hooks"
TARGET="$(git -C "$REPO" rev-parse --git-path hooks)"

if [ ! -d "$SOURCE" ]; then
  echo "no hooks to install: $SOURCE does not exist" >&2
  exit 1
fi

remove=false
case "${1:-}" in
  --remove) remove=true ;;
  "") ;;
  *) echo "unknown argument: $1" >&2; exit 2 ;;
esac

for hook in "$SOURCE"/*; do
  [ -e "$hook" ] || continue
  name="$(basename "$hook")"
  destination="$TARGET/$name"

  if [ "$remove" = true ]; then
    if [ -e "$destination" ]; then
      rm -f "$destination"
      echo "removed $name"
    else
      echo "$name was not installed"
    fi
    continue
  fi

  # Never clobber a hook silently. Someone else's pre-push may be doing
  # something this script knows nothing about.
  if [ -e "$destination" ] && ! cmp -s "$hook" "$destination"; then
    echo "$name already exists and differs — leaving it alone." >&2
    echo "  inspect:  $destination" >&2
    echo "  ours:     $hook" >&2
    continue
  fi

  cp "$hook" "$destination"
  chmod +x "$destination"
  echo "installed $name"
done

if [ "$remove" = false ]; then
  echo
  echo "Hooks live in $TARGET and are not tracked, so this is per-clone."
  echo "Push past a failing gate with: git push --no-verify"
fi
