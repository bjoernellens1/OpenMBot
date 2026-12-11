#!/usr/bin/env bash
# Owner-run, authenticated GitHub CLI setup; no credentials stored here.
set -euo pipefail
repo=bjoernellens1/OpenMBot
owner=bjoernellens1
milestone=v0.1
title="OpenMBot v0.1"

gh auth status
gh repo edit "$repo" --description "Community-maintained open robotics foundation for mBot2 and CyberPi" --enable-issues --enable-projects --enable-discussions --enable-squash-merge --delete-branch-on-merge --add-topic mbot2,cyberpi,robotics,micropython,ros2
if ! gh api --paginate "repos/$repo/milestones?state=all&per_page=100" --jq '.[].title' | grep -Fx "$milestone" >/dev/null; then
  gh api -X POST "repos/$repo/milestones" -f title="$milestone" -f description="Bounded release; see ROADMAP.md" >/dev/null
fi
for gate in G0 G1 G2 G3 G4 parallel community; do
  gh label create "gate:$gate" --repo "$repo" --color 64748B --description "OpenMBot roadmap gate: $gate" --force
done
project=$(gh project list --owner "$owner" --limit 100 --format json --jq '.projects[] | select(.title=="OpenMBot v0.1" and .closed==false) | .number')
if [[ -z "$project" ]]; then
  project=$(gh project create --owner "$owner" --title "$title" --format json --jq .number)
elif [[ "$project" == *$'\n'* ]]; then
  echo "Multiple projects named $title; resolve manually." >&2; exit 1
fi
gh project edit "$project" --owner "$owner" --visibility PUBLIC --description "Execution board for OpenMBot ROADMAP.md"
gh project link "$project" --owner "$owner" --repo "$repo"
existing=$(gh project item-list "$project" --owner "$owner" --limit 100 --format json --jq '.items[].content.url // empty')
while IFS=$'\t' read -r number issue_title url; do
  case "$issue_title" in
    G1–G3:*) gate=parallel ;;
    G0–G4:*) gate=community ;;
    G0:*) gate=G0 ;;
    G1:*) gate=G1 ;;
    G2:*) gate=G2 ;;
    G3:*) gate=G3 ;;
    G4:*) gate=G4 ;;
    *) continue ;;
  esac
  gh issue edit "$number" --repo "$repo" --milestone "$milestone" --add-label "gate:$gate"
  if ! grep -Fx "$url" <<< "$existing" >/dev/null; then
    gh project item-add "$project" --owner "$owner" --url "$url" >/dev/null
  fi
done < <(gh issue list --repo "$repo" --state open --limit 100 --json number,title,url --jq '.[] | [.number,.title,.url] | @tsv')
echo "Project: https://github.com/users/$owner/projects/$project"
echo "Configure main ruleset after CI passes; see docs/PROJECT.md."
