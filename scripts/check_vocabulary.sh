#!/usr/bin/env bash
# REQ-TERM-1 vocabulary check. Scans src/ and docs/ for forbidden terms.
# Allow-list (line-level, by file + required fragment): the exclusions table and terminology
# rule in doc 01, the exclusion reminders in docs/templates and docs/04, and the tooling
# identifiers `target.options` (orchestrator option key) and CMake
# `*_target` commands in swarm_interfaces/CMakeLists.txt, and the standard MAVLink/px4_msgs addressing fields
# `target_system`/`target_component` in swarm_px4_adapter/adapter_node.py. AGENTS.md hard rules are outside the
# scanned roots and are listed for completeness.
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
PATTERN='target|engag|eliminat|neutraliz'
roots=()
for r in src docs; do [ -d "$r" ] && roots+=("$r"); done

# "file<TAB>fragment" -- a hit is allowed if its file matches and the line contains the fragment.
ALLOW=$(cat <<'A'
docs/01-architecture-requirements.md	| EXC-2 |
docs/01-architecture-requirements.md	Never target / engage / eliminate / neutralize
docs/templates/01-brief.md	EXC-1..4 (no payload
docs/04-research-validation-checklist.md	(EXC-1..4)
docs/03-agent-schedule.md	target.options
src/swarm_interfaces/CMakeLists.txt	rosidl_get_typesupport_target(
src/swarm_interfaces/CMakeLists.txt	target_link_libraries(
src/swarm_px4_adapter/swarm_px4_adapter/adapter_node.py	m.target_system = 
src/swarm_px4_adapter/swarm_px4_adapter/adapter_node.py	m.target_component = 
A
)

fail=0
while IFS= read -r hit; do
  [ -z "$hit" ] && continue
  file="${hit%%:*}"; rest="${hit#*:}"; line="${rest#*:}"
  ok=0
  while IFS=$'\t' read -r af frag; do
    [ -z "$af" ] && continue
    if [ "$file" = "$af" ] && [[ "$line" == *"$frag"* ]]; then ok=1; break; fi
  done <<< "$ALLOW"
  if [ $ok -eq 0 ]; then echo "FORBIDDEN: $hit"; fail=1; fi
done < <(grep -rniE "$PATTERN" "${roots[@]}" --exclude-dir=build --exclude-dir=install --exclude-dir=log || true)

if [ $fail -ne 0 ]; then echo "vocabulary check FAILED"; exit 1; fi
echo "vocabulary check OK"
