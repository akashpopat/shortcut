#!/usr/bin/env bash
# Re-applies Shortcut branding to user-visible strings inherited from CoMaps.
#
# Safe to run repeatedly. Run it after every upstream merge (tools/shortcut/sync-upstream.sh
# does this for you), because upstream translation updates re-introduce the CoMaps name.
#
# Only localized string resources and two bundled HTML pages are touched. Credits and
# attribution (NOTICE, README, store listings, code comments) are intentionally left alone,
# and strings that describe CoMaps' own services keep the CoMaps name.
set -euo pipefail

cd "$(git rev-parse --show-toplevel)"

APP_NAME="Shortcut"
REPO_URL="https://github.com/akashpopat/shortcut"

files=()
while IFS= read -r -d '' f; do files+=("$f"); done < <(
  find android/app/src/main/res -type f -path '*/values*/strings.xml' -print0
  find iphone/Maps/LocalizedStrings -type f \( -name 'Localizable.strings' -o -name 'InfoPlist.strings' -o -name 'Localizable.stringsdict' \) -print0
)

# 1. App name. Matches inflected forms too (e.g. Finnish "CoMapsin", Japanese "CoMapsは") and names
#    right after a literal "\n" escape. Skips URLs/handles such as t.me/CoMapsApp, sopuli.xyz/c/CoMaps
#    and @CoMaps.
# 2. Download links and the support e-mail point to this repository.
# 3. Strings about CoMaps' services keep the CoMaps name: the default map server is CoMaps', and the
#    "volunteer" link opens the CoMaps community page.
perl -pi -e "
  s#https?://(www\.)?comaps\.app/download/?#${REPO_URL}#g;
  s#support\@comaps\.app#${REPO_URL}/issues#g;
  s#(?:(?<=\\\\n)|(?<![A-Za-z/\@.]))CoMaps(?!App)#${APP_NAME}#g;
  if (/name=\"(download_resources_custom_url_message|how_to_support_us)\"|^\"(download_resources_custom_url_message|volunteer)\"/) { s#${APP_NAME}#CoMaps#g; }
" "${files[@]}"

# Bundled welcome page (desktop first run).
perl -0pi -e "
  s#(?<!\">)\bCoMaps\b#${APP_NAME}#g;
  s#<p>And of course, you always can check project updates on Codeberg:.*?</p>#<p>Project updates and source code: <a href=\"${REPO_URL}\">${REPO_URL}</a></p>#s;
  s#<p>Or you can check our website:.*?</p>#<p>${APP_NAME} is a fork of <a href=\"https://codeberg.org/comaps/comaps\">CoMaps</a>.</p>#s;
" data/welcome.html

# In-app credits page: the intro sentence names the app itself; every credit stays, and the CoMaps
# credit is re-added if an upstream merge dropped it (Apache-2.0 attribution).
perl -pi -e "s#<strong>CoMaps</strong>#<strong>${APP_NAME}</strong>#g" data/copyright.html
if ! grep -q 'codeberg.org/comaps/comaps">CoMaps</a> (Shortcut is a fork of CoMaps)' data/copyright.html; then
  perl -0pi -e 's#(&copy; 2025 Organic Maps Contributors; <a href="\#apache2-license" class="license">Apache License</a></li>\n)#$1\n    <li><a href="https://codeberg.org/comaps/comaps">CoMaps</a> (Shortcut is a fork of CoMaps)<br>\n      &copy; 2026 CoMaps Contributors; <a href="\#apache2-license" class="license">Apache License</a></li>\n#' data/copyright.html
  grep -q 'Shortcut is a fork of CoMaps' data/copyright.html || { echo "ERROR: could not re-add the CoMaps credit to data/copyright.html" >&2; exit 1; }
fi

echo "Rebranded ${#files[@]} string files. Remaining CoMaps mentions (expected: URLs, handles, CoMaps services):"
grep -ho 'CoMaps[A-Za-z]*' "${files[@]}" | sort | uniq -c | sort -rn | head -10
