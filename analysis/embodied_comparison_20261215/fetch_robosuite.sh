#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
commit=fbee5844ff5632f5b5698e204ec5357ca50be0df
env -u HTTP_PROXY -u HTTPS_PROXY -u ALL_PROXY -u http_proxy -u https_proxy -u all_proxy curl -q --noproxy '*' -fLsS --connect-timeout 15 --retry 3 --continue-at - --output vendor/robosuite-1.4.0.tar.gz "https://codeload.github.com/ARISE-Initiative/robosuite/tar.gz/$commit"
sha256sum vendor/robosuite-1.4.0.tar.gz
mkdir -p vendor/robosuite-src
tar -xf vendor/robosuite-1.4.0.tar.gz -C vendor/robosuite-src --strip-components=1
