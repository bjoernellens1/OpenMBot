#!/usr/bin/env bash
# Populate an initialized GitHub wiki without overwriting existing user pages.
set -euo pipefail
repo=bjoernellens1/OpenMBot
root=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
remote="https://github.com/$repo.wiki.git"

gh auth status
gh repo edit "$repo" --enable-wiki
# Use the owner's local gh credentials only; never store or print a token.
wiki_git() {
  git -c credential.helper= -c 'credential.helper=!gh auth git-credential' "$@"
}
if ! wiki_git ls-remote --exit-code "$remote" HEAD >/dev/null 2>&1; then
  echo "Wiki is not accessible or has no initial page. GitHub requires an initial page created in the browser."
  echo "Open https://github.com/$repo/wiki, create the Home page, then run bash scripts/setup-wiki.sh."
  echo "If the wiki already exists, check authentication and wiki access before retrying."
  exit 1
fi

work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT
wiki_git clone -- "$remote" "$work/wiki"
for page in "$root"/docs/wiki/*.md; do
  name=$(basename "$page")
  target="$work/wiki/$name"
  if [[ ! -e "$target" ]]; then
    cp "$page" "$target"
  elif cmp -s "$page" "$target"; then
    continue
  elif [[ "$name" == Home.md && "$(tr -d '\r\n' < "$target")" == "Welcome to the OpenMBot wiki!" ]]; then
    cp "$page" "$target"
  else
    echo "Preserving existing wiki page: $name (seed available at docs/wiki/$name)"
  fi
done

wiki_git -C "$work/wiki" add -- '*.md'
if ! wiki_git -C "$work/wiki" diff --cached --quiet; then
  wiki_git -C "$work/wiki" commit -m "Seed OpenMBot wiki navigation and getting-started pages"
  wiki_git -C "$work/wiki" push origin HEAD
fi
echo "Wiki: https://github.com/$repo/wiki"
