#pragma once

#define OSM_OAUTH2_REDIRECT_URI "cm://oauth2/osm/callback"
#define OSM_OAUTH2_SCOPE "read_prefs write_api write_notes"
#define OSM_OAUTH2_CLIENT_ID_PROD "feHq7fMSmKzZD6XLgPPah3whHPbavSTrJCgwhLMmqT0"
#define OSM_OAUTH2_CLIENT_ID_DEV "Tj8yyx3FWy_N5wz6sUTAXTM6YBAiwVgM7sRLrLix2u8"
#define OSM_OAUTH2_BASE_URL_PROD "https://www.openstreetmap.org"
#define OSM_OAUTH2_API_URL_PROD "https://api.openstreetmap.org"
#define OSM_OAUTH2_BASE_URL_DEV "https://master.apis.dev.openstreetmap.org"

// Shortcut: product name sent in the User-Agent header of metaserver and map download requests.
// Required by the CoMaps CDN usage policy for forks: https://codeberg.org/comaps/Governance/src/branch/main/CDN_USAGE.md
#define APP_USER_AGENT_PRODUCT "Shortcut"

#define MWM_GEOLOCATION_SERVER ""
#define DIFF_LIST_URL ""
#define METASERVER_URL "https://cdn-us-1.comaps.app"
#define DEFAULT_URLS_JSON R"([ "https://comaps.firewall-gateway.de/", "https://cdn-us-2.comaps.tech/", "https://cdn-fi-1.comaps.app/", "https://comaps.openstreetmap.fr/", "https://comaps-it1.unfoxo.it/", "https://comaps-cdn.s3-website.cloud.ru/", "https://mapgen-fi-1.comaps.app/" ])"
#define DEFAULT_CONNECTION_CHECK_IP "151.101.195.52"  // For now the IP of comaps.app (Fastly CDN)
// Shortcut: no default TraFF server. An empty URL means the HTTP traffic source is disabled
// until the user enters a server URL in the traffic settings (live traffic is off by default).
#define TRAFFIC_HTTP_URL_DEFAULT     ""
#define USER_BINDING_PKCS12 ""
#define USER_BINDING_PKCS12_PASSWORD ""
#define COUNTRIES_TXT_SIGNATURE_HEX "91c0a9f6aa182371f047e256ab46489211acc2b51b13197fbe8c94eaa9749c7b"

// The app is compatible with maps belonging to the following or earlier map series:
#define MAP_SERIES "2026.10.27"
