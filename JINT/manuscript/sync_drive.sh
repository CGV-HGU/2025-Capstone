#!/usr/bin/env bash
set -euo pipefail

export PATH="$HOME/.local/bin:$PATH"

remote="${DRIVE_REMOTE:-msg}"
folder="${DRIVE_FOLDER:-JINT_V-LiDAR}"
with_zips="${DRIVE_WITH_ZIPS:-0}"
with_team="${DRIVE_WITH_TEAM:-0}"
dry_run=0

while (($# > 0)); do
  case "$1" in
    --remote)
      remote=${2:?"--remote requires a value"}
      shift 2
      ;;
    --folder)
      folder=${2:?"--folder requires a value"}
      shift 2
      ;;
    --with-zips)
      with_zips=1
      shift
      ;;
    --with-team)
      with_team=1
      shift
      ;;
    --dry-run)
      dry_run=1
      shift
      ;;
    --help|-h)
      cat <<'EOF'
Usage: sync_drive.sh [--remote NAME] [--folder DIR] [--with-zips] [--with-team] [--dry-run]

Uploads the latest V-lidar초안_<N>.pdf, main.tex, and diff.txt to Google Drive via rclone.
Optional: --with-zips (source/ESM archives), --with-team (author review PDF, 13-tile sheet, Phase B plan & static_log.csv).
Defaults: remote=msg (DRIVE_REMOTE), folder=JINT_V-LiDAR (DRIVE_FOLDER).
EOF
      exit 0
      ;;
    *)
      echo "Unknown option: $1" >&2
      exit 2
      ;;
  esac
done

if ! command -v rclone >/dev/null 2>&1; then
  echo "rclone not found in PATH ($PATH)" >&2
  exit 1
fi

if ! rclone listremotes | grep -qx "${remote}:"; then
  echo "rclone remote '${remote}:' is not configured. Run: rclone config create ${remote} drive scope=drive config_is_local=true" >&2
  exit 1
fi

manuscript_dir=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
jint_dir=$(cd "$manuscript_dir/.." && pwd)
repo_dir=$(git -C "$manuscript_dir" rev-parse --show-toplevel 2>/dev/null || echo "$jint_dir")

latest_pdf=$(python3 - "$jint_dir" <<'PY'
import re, sys
from pathlib import Path

jint_dir = Path(sys.argv[1])
matches = []
for p in jint_dir.glob("V-lidar초안_*.pdf"):
    m = re.fullmatch(r"V-lidar초안_(\d+)\.pdf", p.name)
    if m:
        matches.append((int(m.group(1)), p))
if not matches:
    sys.exit(1)
matches.sort()
print(matches[-1][1])
PY
) || {
  echo "No V-lidar초안_<N>.pdf found in $jint_dir" >&2
  exit 1
}

staging=$(mktemp -d)
trap 'rm -rf -- "$staging"' EXIT

cp "$latest_pdf" "$staging/"
cp "$manuscript_dir/main.tex" "$staging/main.tex"

{
  echo "# JINT manuscript diff summary"
  echo "# Generated: $(date -Iseconds)"
  echo "# PDF: $(basename -- "$latest_pdf")"
  if git -C "$repo_dir" rev-parse --is-inside-work-tree >/dev/null 2>&1; then
    echo "# HEAD: $(git -C "$repo_dir" log -n 1 --oneline)"
    if [[ -n "$(git -C "$repo_dir" status --porcelain -- JINT/manuscript/main.tex)" ]]; then
      echo "# Range: HEAD -> working tree (uncommitted edits in JINT/manuscript/main.tex)"
      echo
      git -C "$repo_dir" diff HEAD -- JINT/manuscript/main.tex
    elif git -C "$repo_dir" rev-parse --verify HEAD~1 >/dev/null 2>&1; then
      echo "# Range: HEAD~1..HEAD (latest commit diff in JINT/manuscript/main.tex)"
      echo
      git -C "$repo_dir" diff HEAD~1..HEAD -- JINT/manuscript/main.tex
    fi
  else
    echo "# Git repository not detected; diff omitted."
  fi
} > "$staging/diff.txt"

if [[ "$with_zips" == "1" ]]; then
  [[ -f "$manuscript_dir/JINT_draft_source.zip" ]] && cp "$manuscript_dir/JINT_draft_source.zip" "$staging/"
  [[ -f "$jint_dir/analysis/evidence/ESM_2.zip" ]] && cp "$jint_dir/analysis/evidence/ESM_2.zip" "$staging/"
  [[ -f "$jint_dir/planning/submission/JINT_author_review.pdf" ]] && cp "$jint_dir/planning/submission/JINT_author_review.pdf" "$staging/"
fi

if [[ "$with_team" == "1" ]]; then
  [[ -f "$jint_dir/planning/submission/JINT_author_review.pdf" ]] && cp "$jint_dir/planning/submission/JINT_author_review.pdf" "$staging/"
  [[ -f "$jint_dir/analysis/evidence/marking_band_2plus_contact_sheet.png" ]] && cp "$jint_dir/analysis/evidence/marking_band_2plus_contact_sheet.png" "$staging/"
  [[ -f "$jint_dir/planning/2026-12-02_revision_plan.md" ]] && cp "$jint_dir/planning/2026-12-02_revision_plan.md" "$staging/"
  [[ -f "$jint_dir/planning/field/screening_ab/static_log.csv" ]] && cp "$jint_dir/planning/field/screening_ab/static_log.csv" "$staging/"
fi

dest="${remote}:${folder}"
rclone_flags=(--stats-one-line -v)
if [[ "$dry_run" == "1" ]]; then
  rclone_flags+=(--dry-run)
  echo "[dry-run] Skipping remote mkdir $dest"
else
  rclone mkdir "$dest" "${rclone_flags[@]}"
fi
rclone copy "$staging/" "$dest/" "${rclone_flags[@]}"
echo "Synced to Google Drive ($dest):"
ls -lh "$staging"
