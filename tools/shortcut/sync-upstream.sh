#!/usr/bin/env bash
# Brings new CoMaps commits onto the current branch by cherry-picking them one by one, then re-applies
# Shortcut branding. `main` requires linear history, so upstream is never merged. Needs git 2.45 or later.
#
# Usage: tools/shortcut/sync-upstream.sh [options] [upstream-ref]     (default ref: upstream/main)
#   --dry-run      list what would be picked or skipped; change nothing
#   --no-fetch     don't fetch the upstream remote first
#   -h, --help     show this help
#
# Environment:
#   SHORTCUT_COMMIT_TRAILER   text appended, after a blank line, to the Shortcut commit the script creates at
#                             the end (for example Co-Authored-By lines)
#
# Tracked files (tools/shortcut/):
#   UPSTREAM_SYNCED    the last upstream commit already synced
#   UPSTREAM_SKIPPED   "<commit> <reason>" per line: upstream commits never to pick (dropped by hand, or ported
#                      another way), and upstream merges whose own changes were ported by hand
#   UPSTREAM_IMPORTED  "<commit> <note>" per line: tips of upstream history imported earlier as a single commit
#                      (e.g. CoMaps' traffic branch in #370); their history is never picked
#
# How it works
# - Picks `git rev-list --reverse --topo-order --no-merges <tip> --not <synced> <imported tips>` in that order
#   with `git cherry-pick -x`, so upstream authors stay the authors and every commit names its upstream commit.
# - Upstream merge commits are not picked: the commits on both sides are in the list above, so a merge only
#   adds something if it resolved conflicts by hand ("evil merge"); `-m 1` would re-apply the whole merged side.
#   Each merge is checked with `git show --remerge-diff`. One with changes of its own stops the script until
#   those changes are ported by hand and the merge is listed in UPSTREAM_SKIPPED with where they went.
# - Skipped: commits in UPSTREAM_SKIPPED, commits patch-equivalent to one on this branch (`git cherry`), commits
#   already picked (found by their "(cherry picked from commit ...)" line, so a rerun after a manual fix
#   continues where it stopped), upstream commits that are empty, and picks that turn out empty because the
#   change is already here (e.g. ported earlier by hand).
# - Conflicts resolved automatically; each adds "Ported-by: Shortcut. Conflict resolution: ..." to the message:
#     localized strings (android/app/src/main/res/values*/strings.xml, iphone/Maps/LocalizedStrings/*): if
#       Shortcut's file differs from the merge base only by branding, upstream's text is taken in the
#       conflicting hunks. Otherwise strings.xml and .strings files are checked key by key (merge-strings.pl):
#       entries Shortcut changed and upstream didn't keep Shortcut's text, and the script stops if both changed
#       a key, a Shortcut key would be lost, or the file is another kind (.stringsdict);
#     bundled HTML (data/welcome.html, data/copyright.html): upstream's text in the conflicting hunks;
#     README.md, docs/SHORTCUT.md and tools/shortcut/: Shortcut's version.
#   rebrand.sh re-applies the name at the end. Anything else, including NOTICE (upstream attribution notices must
#   be kept, Apache-2.0 4(d)), stops the script and leaves the file unmerged with instructions.
# - At the end: rebrand.sh, then one Shortcut commit with the branding changes (if any) and the new
#   UPSTREAM_SYNCED (and UPSTREAM_SKIPPED entries for picks that conflict resolution left empty), and a summary.
#   The working tree is left clean.
set -euo pipefail

usage() { sed -n '2,/^set -euo/{/^set -euo/d;s/^# \{0,1\}//;p;}' "$0"; }
die() { echo "sync-upstream: $*" >&2; exit 1; }

ARGS=() # for the "rerun" hint
for a in "$@"; do [ "$a" = --no-fetch ] || ARGS+=("$a"); done
DRY_RUN=0
FETCH=1
TARGET=""
while [ $# -gt 0 ]; do
  case "$1" in
    --dry-run) DRY_RUN=1 ;;
    --no-fetch) FETCH=0 ;;
    -h | --help) usage; exit 0 ;;
    -*) echo "Unknown option: $1" >&2; exit 2 ;;
    *) TARGET="$1" ;;
  esac
  shift
done
TARGET="${TARGET:-upstream/main}"

# cherry-pick --empty=drop needs git 2.45, show --remerge-diff 2.36.
gitver="$(git version | sed -n 's/^git version \([0-9][0-9]*\)\.\([0-9][0-9]*\).*/\1 \2/p')"
[ -n "$gitver" ] || die "cannot parse '$(git version)'"
set -- $gitver
if [ "$1" -lt 2 ] || { [ "$1" -eq 2 ] && [ "$2" -lt 45 ]; }; then
  die "git 2.45 or later is required (found $(git version))"
fi

cd "$(git rev-parse --show-toplevel)"
UPSTREAM_URL="https://codeberg.org/comaps/comaps.git"
SYNCED_FILE="tools/shortcut/UPSTREAM_SYNCED"
SKIPPED_FILE="tools/shortcut/UPSTREAM_SKIPPED"
IMPORTED_FILE="tools/shortcut/UPSTREAM_IMPORTED"
MERGE_STRINGS="$PWD/tools/shortcut/merge-strings.pl"
# Succeeds if Shortcut's version ($2) differs from $1 by more than branding, fails if branding only;
# a crash of merge-strings.pl stops the script.
strings_changed() {
  local rc=0
  perl "$MERGE_STRINGS" changed "$1" "$2" || rc=$?
  if [ "$rc" -gt 1 ]; then
    echo "merge-strings.pl failed (exit $rc) comparing $1 and $2" >&2
    exit 2  # resolve_path runs in a subshell; 2 = unexpected failure
  fi
  return "$rc"
}

if ! git remote get-url upstream >/dev/null 2>&1; then
  git remote add upstream "$UPSTREAM_URL"
fi
if git rev-parse -q --verify CHERRY_PICK_HEAD >/dev/null; then
  die "a cherry-pick is in progress. Finish it ('git cherry-pick --continue') or drop it, then rerun."
fi
if [ "$DRY_RUN" = 0 ] && [ -n "$(git status --porcelain --untracked-files=no)" ]; then
  die "the working tree has uncommitted changes; commit or stash them first."
fi
if [ "$FETCH" = 1 ]; then
  case "$TARGET" in
    upstream/*) git fetch upstream "${TARGET#upstream/}" ;;
  esac
fi

[ -f "$SYNCED_FILE" ] || die "missing $SYNCED_FILE (the last synced upstream commit)."
SYNCED="$(git rev-parse --verify "$(tr -d '[:space:]' <"$SYNCED_FILE")^{commit}")"
TIP="$(git rev-parse --verify "$TARGET^{commit}")"
START="$(git rev-parse HEAD)"
git merge-base --is-ancestor "$SYNCED" "$TIP" || die "$SYNCED_FILE ($SYNCED) is not an ancestor of $TARGET. Was upstream rewritten?"
if [ "$SYNCED" = "$TIP" ]; then
  echo "Already in sync with $TARGET ($(git rev-parse --short "$TIP"))."
  exit 0
fi

WORK="$(mktemp -d)"
trap 'rm -rf "$WORK"' EXIT

# "<full sha> <rest>" lines of a tracked list; comments and blank lines are ignored. $2 = 1: unknown commits are
# an error, 0: ignored.
read_list() {
  local file="$1" strict="$2" c rest full
  [ -f "$file" ] || return 0
  while read -r c rest; do
    case "$c" in '' | '#'*) continue ;; esac
    if full="$(git rev-parse -q --verify "$c^{commit}" 2>/dev/null)"; then
      printf '%s %s\n' "$full" "$rest"
    elif [ "$strict" = 1 ]; then
      die "$file: unknown commit $c"
    fi
  done <"$file"
}
read_list "$SKIPPED_FILE" 1 >"$WORK/skiplist"
read_list "$IMPORTED_FILE" 0 >"$WORK/imported"
not_imported=()
while read -r c _; do not_imported+=("$c"); done <"$WORK/imported"
reason() { sed -n "s/^$1 //p" "$WORK/skiplist" | head -1; }

# Upstream commits already on this branch: patch-equivalent ones ("-" in git cherry) and earlier picks.
git cherry HEAD "$TIP" "$SYNCED" | sed -n 's/^- //p' >"$WORK/equivalent"
git log --format=%B "$TIP..HEAD" | sed -n 's/^(cherry picked from commit \([0-9a-f]\{40\}\))$/\1/p' >"$WORK/picked"

todo=() skip_listed=() skip_equiv=() skip_picked=() skip_upstream_empty=() skip_empty=() skip_resolved_empty=()
done_list=() resolved_list=() merges=() evil_merges=() unported_merges=() warnings=() new_skips=()
range=("$TIP" --not "$SYNCED" ${not_imported[@]+"${not_imported[@]}"})
git rev-list --reverse --topo-order --no-merges "${range[@]}" >"$WORK/commits"
while read -r sha; do
  if grep -q "^$sha " "$WORK/skiplist"; then
    skip_listed+=("$sha")
  elif grep -qx "$sha" "$WORK/picked"; then
    skip_picked+=("$sha")
  elif grep -qx "$sha" "$WORK/equivalent"; then
    skip_equiv+=("$sha")
  elif [ "$(git rev-list --parents -n 1 "$sha" | wc -w)" -eq 2 ] && git diff-tree --quiet "$sha^" "$sha"; then
    skip_upstream_empty+=("$sha")
  else
    todo+=("$sha")
  fi
done <"$WORK/commits"
git rev-list --reverse --topo-order --merges "${range[@]}" >"$WORK/merges"
while read -r sha; do
  merges+=("$sha")
  git show --remerge-diff --format= "$sha" >"$WORK/remerge" || die "git show --remerge-diff $sha failed"
  if [ -s "$WORK/remerge" ]; then
    evil_merges+=("$sha")
    grep -q "^$sha " "$WORK/skiplist" || unported_merges+=("$sha")
  fi
done <"$WORK/merges"

line() { git log -1 --format='%h %s' "$1"; }
list() { # $1 = title, rest = commits
  local title="$1" s
  shift
  echo "$title: $#"
  for s in "$@"; do echo "  $(line "$s")"; done
}
lines() { # $1 = title, rest = text lines
  local title="$1" s
  shift
  echo "$title: $#"
  for s in "$@"; do echo "  $s"; done
}
listed() { # commits with their UPSTREAM_SKIPPED reasons
  local s
  for s in "$@"; do echo "$(line "$s") -- $(reason "$s")"; done
}
summary() {
  echo
  echo "== Sync summary: upstream $(git rev-parse --short "$SYNCED")..$(git rev-parse --short "$TIP") =="
  if [ ${#not_imported[@]} -gt 0 ]; then
    echo "Excluded history of imported tips ($IMPORTED_FILE): $(printf '%.9s ' "${not_imported[@]}")"
  fi
  list "${PICKED_TITLE:-Picked}" ${done_list[@]+"${done_list[@]}"}
  lines "Conflicts resolved automatically" ${resolved_list[@]+"${resolved_list[@]}"}
  local s=() l
  if [ ${#skip_listed[@]} -gt 0 ]; then while IFS= read -r l; do s+=("$l"); done < <(listed "${skip_listed[@]}"); fi
  lines "Skipped, listed in $SKIPPED_FILE" ${s[@]+"${s[@]}"}
  list "Skipped, patch-equivalent commit already here" ${skip_equiv[@]+"${skip_equiv[@]}"}
  list "Skipped, picked by an earlier run" ${skip_picked[@]+"${skip_picked[@]}"}
  list "Skipped, empty upstream commit" ${skip_upstream_empty[@]+"${skip_upstream_empty[@]}"}
  list "Skipped, change already present (pick was empty)" ${skip_empty[@]+"${skip_empty[@]}"}
  lines "Skipped, nothing left after resolving conflicts (added to $SKIPPED_FILE)" \
    ${skip_resolved_empty[@]+"${skip_resolved_empty[@]}"}
  list "Skipped upstream merge commits" ${merges[@]+"${merges[@]}"}
  if [ ${#evil_merges[@]} -gt 0 ]; then
    list "Merges with changes of their own (git show --remerge-diff <sha>)" "${evil_merges[@]}"
  fi
  if [ ${#unported_merges[@]} -gt 0 ]; then
    list "NOT PORTED YET (not in $SKIPPED_FILE)" "${unported_merges[@]}"
  fi
  if [ ${#warnings[@]} -gt 0 ]; then lines "Warnings" "${warnings[@]}"; fi
}

if [ "$DRY_RUN" = 1 ]; then
  done_list=(${todo[@]+"${todo[@]}"})
  PICKED_TITLE="Would pick (cherry-picks that turn out empty are skipped then)" summary
  exit 0
fi
if [ ${#unported_merges[@]} -gt 0 ]; then
  summary
  cat >&2 <<EOF

Stopped before picking: upstream merges above carry changes of their own (conflict resolutions). Port those
changes by hand, then list each merge in $SKIPPED_FILE as "<sha> own changes ported in <commit>", commit
that, and rerun.
EOF
  exit 1
fi

is_branded_text() {
  case "$1" in
    android/app/src/main/res/values*/strings.xml | iphone/Maps/LocalizedStrings/* | data/welcome.html | data/copyright.html) return 0 ;;
  esac
  return 1
}
is_strings() {
  case "$1" in
    android/app/src/main/res/values*/strings.xml | iphone/Maps/LocalizedStrings/*) return 0 ;;
  esac
  return 1
}
is_ours() {
  case "$1" in
    README.md | docs/SHORTCUT.md | tools/shortcut/*) return 0 ;;
  esac
  return 1
}

# Joins "<what was done>|<path>" notes into one sentence, grouping paths by what was done.
describe() {
  [ $# -gt 0 ] || return 0
  printf '%s\n' "$@" | awk -F'|' '
    !($1 in paths) { order[++n] = $1; paths[$1] = $2; next }
    { paths[$1] = paths[$1] ", " $2 }
    END { for (i = 1; i <= n; i++) printf "%s%s %s", (i > 1 ? "; " : ""), order[i], paths[order[i]] }'
  if printf '%s\n' "$@" | grep -q "^took upstream's"; then
    printf '%s' "; the Shortcut name is re-applied by rebrand.sh in the closing sync commit"
  fi
}

# Writes $1 with conflict markers to the working tree and leaves it unmerged in the index, for a human.
leave_conflicted() {
  local f="$1"
  git show ":1:$f" >"$WORK/base" && git show ":2:$f" >"$WORK/ours" && git show ":3:$f" >"$WORK/theirs" || return 2
  git merge-file -p -L Shortcut -L base -L upstream "$WORK/ours" "$WORK/base" "$WORK/theirs" >"$f" ||
    [ $? -lt 128 ] || return 2
}

# Resolves one conflicted path and prints "<what was done>|<path>". Returns 1 if the path needs a human (it is
# left unmerged; a reason may be printed instead), 2 on an unexpected error.
resolve_path() {
  local f="$1" stages kind
  stages="$(git ls-files -u -- "$f" | awk '{print $3}' | sort -u | tr -d '\n')" || return 2
  if is_ours "$f"; then
    if [[ "$stages" == *2* ]]; then
      { git checkout --ours -- "$f" && git add -- "$f"; } || return 2
    else
      git rm -q -- "$f" || return 2
    fi
    echo "kept Shortcut's version of|$f"
    return 0
  fi
  is_branded_text "$f" || return 1
  case "$stages" in
    123)
      { git show ":1:$f" >"$WORK/base" && git show ":2:$f" >"$WORK/ours" && git show ":3:$f" >"$WORK/theirs"; } || return 2
      git merge-file -p --theirs "$WORK/ours" "$WORK/base" "$WORK/theirs" >"$WORK/merged" || [ $? -lt 128 ] || return 2
      if is_strings "$f" && strings_changed "$WORK/base" "$WORK/ours"; then
        case "$f" in
          *.xml) kind=xml ;;
          *.strings) kind=strings ;;
          *)
            echo "Shortcut changed it beyond branding and it has no per-key check"
            leave_conflicted "$f" || return 2
            return 1 ;;
        esac
        if ! perl "$MERGE_STRINGS" merge "$kind" "$WORK/base" "$WORK/ours" "$WORK/theirs" "$WORK/merged" \
          >"$WORK/fixed" 2>"$WORK/findings"; then
          grep -q '^conflict:' "$WORK/findings" || { cat "$WORK/findings" >&2; return 2; }
          grep '^conflict:' "$WORK/findings" | sed 's/^conflict: //' | paste -sd ';' -
          leave_conflicted "$f" || return 2
          return 1
        fi
        sed -n "s|^warning: |$f: |p" "$WORK/findings" >>"$WORK/warnings"
        cp "$WORK/fixed" "$f" || return 2
        git add -- "$f" || return 2
        if grep -q '^kept:' "$WORK/findings"; then
          echo "took upstream's text in the conflicting hunks, keeping the changes that merged cleanly and Shortcut's own entries ($(sed -n 's/^kept: //p' "$WORK/findings" | paste -sd ',' -)), of|$f"
        else
          echo "took upstream's text in the conflicting hunks, keeping the changes that merged cleanly, of|$f"
        fi
      else
        cp "$WORK/merged" "$f" || return 2
        git add -- "$f" || return 2
        echo "took upstream's text in the conflicting hunks, keeping the changes that merged cleanly, of|$f"
      fi ;;
    12) # deleted upstream, changed here
      { git show ":1:$f" >"$WORK/base" && git show ":2:$f" >"$WORK/ours"; } || return 2
      if strings_changed "$WORK/base" "$WORK/ours"; then
        echo "deleted upstream, but Shortcut changed it beyond branding"
        return 1
      fi
      git rm -q -- "$f" || return 2
      echo "took upstream's deletion of|$f" ;;
    23) # added on both sides
      { git show ":2:$f" >"$WORK/ours" && git show ":3:$f" >"$WORK/theirs"; } || return 2
      if strings_changed "$WORK/theirs" "$WORK/ours"; then
        echo "added by both Shortcut and upstream with different content"
        return 1
      fi
      { git checkout --theirs -- "$f" && git add -- "$f"; } || return 2
      echo "took upstream's version of|$f" ;;
    *)
      echo "unexpected conflict stages $stages"
      return 1 ;;
  esac
}

# Upstream's message as is, the -x line placed where git puts it, then the Ported-by line wrapped as a trailer.
port_message() { # $1 = sha, $2 = resolution text
  local msg sep=$'\n'
  msg="$(git log -1 --format=%B "$1" | sed -e :a -e '/^\n*$/{$d;N;ba' -e '}')"
  if [ -n "$(printf '%s\n' "$msg" | git interpret-trailers --parse)" ]; then sep=""; fi
  printf '%s\n%s(cherry picked from commit %s)\n' "$msg" "$sep" "$1"
  printf 'Ported-by: Shortcut. Conflict resolution: %s.\n' "$2" | fold -s -w 100 | sed -e '2,$s/^/ /' -e 's/ *$//'
}

: >"$WORK/warnings"
for sha in ${todo[@]+"${todo[@]}"}; do
  before="$(git rev-parse HEAD)"
  echo "-- $(line "$sha")"
  if git cherry-pick -x --empty=drop "$sha" >"$WORK/out" 2>&1; then
    if [ "$(git rev-parse HEAD)" = "$before" ]; then skip_empty+=("$sha"); else done_list+=("$sha"); fi
    continue
  fi
  if ! git rev-parse -q --verify CHERRY_PICK_HEAD >/dev/null; then
    cat "$WORK/out" >&2
    die "git cherry-pick $sha failed before applying anything."
  fi
  if [ -z "$(git diff --name-only --diff-filter=U)" ] && git diff --cached --quiet; then
    # Stopped without conflicts and with nothing to commit: the pick is empty.
    git cherry-pick --skip >/dev/null 2>&1 || die "git cherry-pick --skip failed for $sha"
    skip_empty+=("$sha")
    continue
  fi

  notes=() unresolved=()
  while IFS= read -r f; do
    rc=0
    note="$(resolve_path "$f")" || rc=$?
    case $rc in
      0) notes+=("$note") ;;
      1) unresolved+=("$f${note:+ ($note)}") ;;
      *) die "resolving $f failed unexpectedly (the cherry-pick of $sha is left in progress)" ;;
    esac
  done < <(git diff --name-only --diff-filter=U)
  while IFS= read -r w; do warnings+=("$(line "$sha"): $w"); done <"$WORK/warnings"
  : >"$WORK/warnings"

  if [ ${#unresolved[@]} -gt 0 ]; then
    already=""
    if [ ${#notes[@]} -gt 0 ]; then already="Already resolved automatically: $(describe "${notes[@]}")"$'\n'; fi
    summary
    cat >&2 <<EOF

Stopped at $(line "$sha"). Resolve these by hand (left unmerged):
$(printf '  %s\n' "${unresolved[@]}")
${already}Then either
  git add <paths>
  git cherry-pick --continue    # add "Ported-by: Shortcut. Conflict resolution: <what you did>" to the message
or drop the commit:
  git cherry-pick --skip
  echo "$sha <reason>" >> $SKIPPED_FILE && git add $SKIPPED_FILE && git commit
and rerun (it continues with the remaining commits):
  tools/shortcut/sync-upstream.sh --no-fetch ${ARGS[*]+"${ARGS[*]}"}
EOF
    exit 1
  fi

  text="$(describe ${notes[@]+"${notes[@]}"})"
  if git diff --cached --quiet; then # e.g. the only change was to a file where Shortcut's version is kept
    git cherry-pick --skip >/dev/null 2>&1 || die "git cherry-pick --skip failed for $sha"
    skip_resolved_empty+=("$(line "$sha"): $text")
    new_skips+=("$sha nothing left after conflict resolution: $text")
    continue
  fi
  port_message "$sha" "$text" >"$WORK/msg"
  git commit -q --no-verify --cleanup=verbatim -F "$WORK/msg" \
    --author="$(git log -1 --format='%an <%ae>' "$sha")" --date="$(git log -1 --format=%aI "$sha")"
  done_list+=("$sha")
  resolved_list+=("$(line "$sha"): $text")
done

git submodule update --init --recursive
tools/shortcut/rebrand.sh >/dev/null
echo "$TIP" >"$SYNCED_FILE"
if [ ${#new_skips[@]} -gt 0 ]; then printf '%s\n' "${new_skips[@]}" >>"$SKIPPED_FILE"; fi
changed=()
while IFS= read -r f; do changed+=("$f"); done < <(git diff --name-only --ignore-submodules=all)
if [ ${#new_skips[@]} -gt 0 ]; then changed+=("$SKIPPED_FILE"); fi # may be new
git add -- "${changed[@]}"
branding=0
for f in "${changed[@]}"; do if is_branded_text "$f"; then branding=$((branding + 1)); fi; done
{
  echo "[shortcut] Sync with CoMaps up to $(git rev-parse --short "$TIP")"
  echo
  echo "Records upstream $(git rev-parse --short=12 "$TIP") (\"$(git log -1 --format=%s "$TIP")\") as the last synced"
  echo "commit in $SYNCED_FILE."
  if [ "$branding" -gt 0 ]; then
    echo
    echo "Re-applies Shortcut branding (tools/shortcut/rebrand.sh) to $branding file(s) changed by the picked"
    echo "upstream commits."
  fi
  if [ ${#evil_merges[@]} -gt 0 ]; then
    echo
    echo "Upstream merges with changes of their own, ported by hand ($SKIPPED_FILE):"
    listed "${evil_merges[@]}" | sed 's/^/- /'
  fi
  sk=()
  for s in ${skip_listed[@]+"${skip_listed[@]}"}; do
    case " ${evil_merges[*]-} " in *" $s "*) ;; *) sk+=("$s") ;; esac
  done
  if [ ${#sk[@]} -gt 0 ] || [ ${#new_skips[@]} -gt 0 ]; then
    echo
    echo "Upstream commits not picked ($SKIPPED_FILE):"
    if [ ${#sk[@]} -gt 0 ]; then listed "${sk[@]}" | sed 's/^/- /'; fi
    for s in ${skip_resolved_empty[@]+"${skip_resolved_empty[@]}"}; do echo "- $s"; done
  fi
  if [ -n "${SHORTCUT_COMMIT_TRAILER:-}" ]; then
    echo
    printf '%s\n' "$SHORTCUT_COMMIT_TRAILER"
  fi
} | git commit -q --no-verify --cleanup=verbatim -F -

summary
if [ -n "$(git status --porcelain --untracked-files=no)" ]; then
  echo "WARNING: the working tree is not clean after the sync:" >&2
  git status --short --untracked-files=no >&2
  exit 1
fi
echo "Done. Review with: git log --stat $(git rev-parse --short "$START")..HEAD"
