#!/usr/bin/env bash
set -euo pipefail

dist=$1
revision=$2
update="pi-tractor-update-$revision.tar.xz"
test -s "$dist/$update"
image="pi-tractor-orangepizero3w-ubuntu26.04-${revision:0:12}.img.xz"

if ! gh release view latest --json tagName >/dev/null 2>&1; then
  gh release create latest --draft --target "$revision" --title 'pi-tractor latest' --notes "Source revision: $revision"
fi

if [ -f "$dist/$image" ]; then
  gh release upload latest "$dist/$image" "$dist/$image.sha256" "$dist/pi-tractor-image-compatibility.txt" --clobber
fi
gh release upload latest "$dist/$update" --clobber

names=$(gh release view latest --json assets --jq '.assets[].name')
while IFS= read -r name; do
  if [[ "$name" =~ ^pi-tractor-update-[a-f0-9]{40}\.tar\.xz$ && "$name" != "$update" ]]; then
    gh release delete-asset latest "$name" --yes
  fi
  if [ -f "$dist/$image" ] && [[ "$name" =~ ^pi-tractor-orangepizero3w-ubuntu26\.04-[a-f0-9]{12}\.img\.xz(\.sha256)?$ && "$name" != "$image" && "$name" != "$image.sha256" ]]; then
    gh release delete-asset latest "$name" --yes
  fi
done <<< "$names"

gh release edit latest --draft=false --latest --target "$revision" --title 'pi-tractor latest' \
  --notes "Application revision: $revision. The microSD image is rebuilt when the board runtime changes."
repository="repos/${GITHUB_REPOSITORY:?}"
actual=$(gh api "$repository/git/ref/tags/latest" --jq .object.sha)
if [ "$actual" != "$revision" ]; then
  gh api --method PATCH "$repository/git/refs/tags/latest" -f sha="$revision" -F force=true >/dev/null
fi
test "$(gh api "$repository/releases/latest" --jq .tag_name)" = latest
