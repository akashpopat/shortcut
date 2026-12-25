#!/usr/bin/env bash
# Re-applies Shortcut branding to user-visible strings inherited from CoMaps.
#
# Safe to run repeatedly. Run it after every upstream merge (tools/shortcut/sync-upstream.sh
# does this for you), because upstream translation updates re-introduce the CoMaps name.
#
# Only localized string resources are touched. Credits and attribution (copyright.html,
# NOTICE, README, store listings, code comments) are intentionally left alone.
set -euo pipefail

cd "$(git rev-parse --show-toplevel)"

APP_NAME="Shortcut"
REPO_URL="https://github.com/akashpopat/shortcut"

files=()
while IFS= read -r -d '' f; do files+=("$f"); done < <(
  find android/app/src/main/res -type f -path '*/values*/strings.xml' -print0
  find iphone/Maps/LocalizedStrings -type f \( -name 'Localizable.strings' -o -name 'InfoPlist.strings' -o -name 'Localizable.stringsdict' \) -print0
  printf '%s\0' data/welcome.html
)

perl -pi -e "
  s#https?://(www\.)?comaps\.app/download/?#${REPO_URL}#g;
  s#support\@comaps\.app#${REPO_URL}/issues#g;
  s#\bCoMaps\b#${APP_NAME}#g;
" "${files[@]}"

# The in-app credits page keeps every credit, but its intro sentence names the app itself.
perl -pi -e "s#<strong>CoMaps</strong>#<strong>${APP_NAME}</strong>#g" data/copyright.html

echo "Rebranded ${#files[@]} files. Remaining 'CoMaps' mentions in them:"
grep -c '\bCoMaps\b' "${files[@]}" 2>/dev/null | grep -v ':0$' || echo "  none"
