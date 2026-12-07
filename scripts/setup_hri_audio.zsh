#!/usr/bin/env zsh
# Download Ubuntu repository packages without installing them system-wide.
set -e
target=${1:-/tmp/jethexa-phase8-audio}
target=${target:A}
mkdir -p "$target"
scratch=$(mktemp -d)
cd "$scratch"
apt-get download espeak-ng espeak-ng-data libespeak-ng1 flite pocketsphinx pocketsphinx-en-us libpocketsphinx3 libsphinxbase3
for deb in *.deb; do
  dpkg-deb -x "$deb" "$target"
done
