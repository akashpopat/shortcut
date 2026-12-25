# Contributing to Shortcut

Shortcut is an experimental, AI-assisted fork of [CoMaps](https://codeberg.org/comaps/comaps). This page describes
how changes are made **in this repository**. CoMaps' own contribution guide (kept for reference and for the code
style documents it links to) is in [CONTRIBUTING_COMAPS.md](CONTRIBUTING_COMAPS.md); its DCO sign-off, AI-usage and
Codeberg/Zulip instructions apply to CoMaps, not to Shortcut.

- **Bugs and ideas:** open an issue at https://github.com/akashpopat/shortcut/issues. Map *data* problems belong in
  OpenStreetMap; problems that also exist in CoMaps are best reported to CoMaps too (in your own words: CoMaps does
  not accept AI-written issue text).
- **Code:** follow the *Change process* in [SHORTCUT.md](SHORTCUT.md#change-process): one issue, one branch, one pull
  request, required checks green, testing section backed by logs or CI runs.
- **AI assistance** is welcome and must be disclosed with a `Co-Authored-By:` trailer naming the tool. The person
  merging is responsible for the change.
- **Ports from Organic Maps or CoMaps** are cherry-picked with `git cherry-pick -x` so the original author and source
  commit are kept. If you resolved conflicts or adapted the change, say so in the commit message
  (`Ported-by: Shortcut. Conflict resolution: …`). Never squash ports.
- **Licence:** contributions are accepted under the repository's [Apache-2.0 licence](../LICENSE). A DCO sign-off is
  not required.
- **Code style:** see [CPP_STYLE.md](CPP_STYLE.md), [JAVA_STYLE.md](JAVA_STYLE.md), [OBJC_STYLE.md](OBJC_STYLE.md),
  [SWIFT_STYLE.md](SWIFT_STYLE.md). CI checks the formatting of changed lines (`git clang-format`).
