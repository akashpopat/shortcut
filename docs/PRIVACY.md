# Shortcut privacy policy

_Last updated: 25 December 2026_

Shortcut is an open source, offline-first maps app. It has no accounts, no ads, no analytics and no tracking.
The Shortcut project runs no servers and receives no data from the app.

## What stays on your device
- Your location, routes, search history, saved places (favorites), tracks and settings are stored only on your device.
- Navigation and search work offline; they don't send your location anywhere.

## When the app uses the network
The app connects to other services only for these purposes:

| Purpose | Who receives the request | What they can see |
|---|---|---|
| Downloading and updating maps | CoMaps map servers (a volunteer-run network; Shortcut uses the CoMaps map format and servers). Servers are listed by the CoMaps meta-server. | Your IP address, the map files you download, and the app name and version (`Shortcut/<version>`). See the [CoMaps CDN policy](https://codeberg.org/comaps/Governance/src/branch/main/CDN_USAGE.md). |
| Editing OpenStreetMap or adding notes (optional, requires your OSM account) | [openstreetmap.org](https://www.openstreetmap.org) | Your edits and notes, which are public and linked to your OSM account. See the [OSM privacy policy](https://osmfoundation.org/wiki/Privacy_Policy). |
| Syncing favorites and tracks with iCloud (optional, iOS) | Apple | Covered by Apple's iCloud terms. |
| Opening websites, phone numbers or links from a place page | The website or app you open | Whatever that service collects. |

## Bug reports
Bug reports are sent only if you choose to, from your own e-mail app. They can include app logs and your device model;
you can review them before sending.

## Changes
Changes to this policy are tracked in this repository's git history.

## Contact
Open an issue at https://github.com/akashpopat/shortcut/issues.
