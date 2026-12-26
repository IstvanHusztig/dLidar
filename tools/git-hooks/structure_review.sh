#!/usr/bin/env bash
# Structure review of every commit by the structure-reviewer agent
# (.claude/agents/structure-reviewer.md). It advises, it blocks nothing.
#
#   structure_review.sh queue         the post-commit hook: queue HEAD
#   structure_review.sh claude-hook   Claude Code PostToolUse / UserPromptSubmit hook (JSON on
#                                     stdin): tells Claude to launch the agent on the queued commits
#
# A commit made outside Claude Code waits in the queue until the next Claude prompt here.
# Queue and reports live in $(git rev-parse --git-common-dir)/structure-review/, untracked.
set -euo pipefail

dir="$(git rev-parse --path-format=absolute --git-common-dir)/structure-review"
queue="$dir/queue"

case "${1:-}" in
queue)
    mkdir -p "$dir"
    git rev-parse HEAD >> "$queue"
    ;;
claude-hook)
    [ -s "$queue" ] || exit 0
    input=$(cat)
    # A subagent cannot launch the reviewer: leave the queue to the main session.
    event=$(python3 -c 'import json, sys
d = json.load(sys.stdin)
print("" if d.get("agent_id") else d.get("hook_event_name", ""))' <<<"$input")
    [ -n "$event" ] || exit 0
    # Taken by rename, so two sessions never review the same commit.
    taken="$queue.$$"
    mv "$queue" "$taken" 2>/dev/null || exit 0
    commits=
    while read -r sha; do
        # An amended or rebased commit is on no branch any more.
        if [ -n "$(git for-each-ref --contains "$sha" --count=1 refs/heads 2>/dev/null)" ] ||
            git merge-base --is-ancestor "$sha" HEAD 2>/dev/null; then
            commits+="$(git log -1 --format='%H %s' "$sha")"$'\n'
        fi
    done < <(awk '!seen[$0]++' "$taken")
    rm -f "$taken"
    [ -n "$commits" ] || exit 0
    python3 -c 'import json, sys; print(json.dumps({"hookSpecificOutput": {"hookEventName": sys.argv[1],
        "additionalContext": "New commits to review for structure:\n" + sys.argv[2] +
        "Launch the structure-reviewer agent once on them (one agent for all), in the background, "
        "and relay its findings to the user when it reports. It does not block other work."}}))' "$event" "$commits"
    ;;
*)
    sed -n '2,11p' "$0"
    exit 2
    ;;
esac
