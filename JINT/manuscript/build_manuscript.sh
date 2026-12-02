#!/usr/bin/env bash
set -euo pipefail

if [[ ${1-} == --help ]]; then
  echo "Usage: $0 [FIELD_LOG [--configuration ID] | --paired-log PAIRED_FIELD_CSV | --chair-log CHAIR_FIELD_CSV | --palgakjeong SESSION_DIR]"
  exit 0
fi
field_log=""
paired_log=""
chair_log=""
range_log=""
if [[ ${1-} == --palgakjeong ]]; then
  if (( $# != 2 )); then echo "--palgakjeong needs a session directory" >&2; exit 2; fi
  range_log=$(realpath -e -- "$2/static_range.csv")
  chair_log=$(realpath -e -- "$2/field_log.csv")
elif [[ ${1-} == --chair-log ]]; then
  if (( $# != 2 )); then echo "--chair-log needs one field CSV" >&2; exit 2; fi
  chair_log=$(realpath -e -- "$2")
elif [[ ${1-} == --paired-log ]]; then
  if (( $# != 2 )); then echo "--paired-log needs one field CSV" >&2; exit 2; fi
  paired_log=$(realpath -e -- "$2")
elif (( $# > 0 )); then
  field_log=$(realpath -e -- "$1")
  shift
fi

cd "$(dirname "${BASH_SOURCE[0]}")"
manuscript=$PWD
staging=$(mktemp -d)
trap 'rm -rf -- "$staging"' EXIT
mkdir "$staging/source"
cp lectern_range_rows.tex references.bib sn-jnl.cls sn-mathphys-num.bst figures/orcid_mark.png "$staging/source/"
cp ../analysis/evidence/lectern_{ranges,field,goals}.csv "$staging/source/"
# The flattened submission archive uses only figures referenced by this manuscript.
while IFS= read -r figure; do
  cp "figures/$figure" "$staging/source/"
done < <(sed -n 's/.*\\includegraphics\[[^]]*\]{\([a-zA-Z0-9_]*\.pdf\)}.*/\1/p' main.tex | sort -u)

if [[ -n $range_log ]]; then
  python3 ../analysis/static_range_results.py "$range_log" \
    --tex "$staging/source/static_range.tex" --public-csv "$staging/source/static_ranges.csv"
  if cmp -s "$staging/source/static_ranges.csv" "$staging/source/lectern_ranges.csv"; then
    rm "$staging/source/static_range.tex"  # This session is already in the main text.
  fi
fi

if [[ -n $chair_log ]]; then
  python3 ../analysis/chair_session_results.py "$chair_log" \
    --tex "$staging/source/chair_session.tex" --public-csv "$staging/source/chair_trials.csv"
  if cmp -s "$staging/source/chair_trials.csv" "$staging/source/lectern_field.csv"; then
    rm "$staging/source/chair_session.tex"
  fi
elif [[ -n $paired_log ]]; then
  python3 ../analysis/paired_field_results.py "$paired_log" \
    --tex "$staging/source/paired_field_rows.tex" --public-csv "$staging/source/paired_trials.csv" \
    --endpoint-figure "$staging/source/paired_endpoint_errors.pdf"
  cp paired_navigation.tex "$staging/source/"
elif [[ -n $field_log ]]; then
  python3 ../analysis/summarize_trials.py "$field_log" \
    --latex-output "$staging/source/formal_trial_rows.tex" \
    --figure-output "$staging/source/formal_trial_outcomes.pdf" "$@"
  cp field_navigation.tex "$staging/source/"
  for sequence in figures/formal_trial_sequence{,_2}.pdf; do
    if [[ -f $sequence ]]; then cp "$sequence" "$staging/source/"; fi
  done
fi

cd "$staging/source"
# The annotated original also builds the coauthors' checklist. Keep that material
# out of the editable source delivered to the journal.
sed -E -e '/^%<\*authorreview>$/,/^%<\/authorreview>$/d' \
  -e '/^[[:space:]]*\\pending\{R[0-9]+\}\{[^{}]*\}[[:space:]]*$/d' \
  "$manuscript/main.tex" > main.tex
if grep -nE 'JINTAuthorReview|\\(pending|reviewbadge|reviewlink|ifdraftreview)|author-checklist' ./*.tex; then
  echo "An internal review note remains in the submission sources." >&2
  exit 1
fi
zip -q "$staging/JINT_draft_source.zip" ./*
unzip -tq "$staging/JINT_draft_source.zip"
unzip -q "$staging/JINT_draft_source.zip" -d "$staging/check"
cd "$staging/check"
latex_options=(-pdf -interaction=nonstopmode -halt-on-error)
latexmk "${latex_options[@]}" main.tex
if grep -Ei 'LaTeX Warning: (Reference|Citation).*undefined|There were undefined (references|citations)' main.log; then
  echo "Unresolved reference in the compiled submission." >&2
  exit 1
fi
cd "$staging/source"
cp "$manuscript/main.tex" main.tex
latexmk "${latex_options[@]}" -jobname=author_review -usepretex='\def\JINTAuthorReview{}' main.tex

# Archive any prior manuscript PDF into ../이전버전/논문수정내역 and bump V-lidar초안_N.pdf.
release_dir=$manuscript/..
archive_dir="$release_dir/이전버전/논문수정내역"
mkdir -p "$archive_dir"
next_version=$(python3 - "$release_dir" "$archive_dir" <<'PY'
import re, sys
from pathlib import Path

dirs = [Path(p) for p in sys.argv[1:]]
nums = []
for d in dirs:
    for p in d.glob("V-lidar초안_*.pdf"):
        m = re.fullmatch(r"V-lidar초안_(\d+)\.pdf", p.name)
        if m:
            nums.append(int(m.group(1)))
print(max(nums, default=0) + 1)
PY
)
archive_pdf() {
  local src=$1
  local base dest stamp
  [[ -e $src ]] || return 0
  base=$(basename -- "$src")
  dest="$archive_dir/$base"
  if [[ -e $dest ]]; then
    stamp=$(date +%Y%m%d_%H%M%S)
    dest="$archive_dir/${base%.pdf}_$stamp.pdf"
  fi
  mv -- "$src" "$dest"
}
shopt -s nullglob
for old_pdf in "$release_dir"/JINT_first_draft.pdf "$release_dir"/V-lidar초안_*.pdf; do
  archive_pdf "$old_pdf"
done
shopt -u nullglob

cp "$staging/check/main.pdf" "$release_dir/V-lidar초안_${next_version}.pdf"
cp author_review.pdf "$manuscript/../planning/submission/JINT_author_review.pdf"
mv "$staging/JINT_draft_source.zip" "$manuscript/JINT_draft_source.zip"
echo "Published: $release_dir/V-lidar초안_${next_version}.pdf"

if [[ "${SYNC_DRIVE:-1}" != "0" ]] && [[ -x "$manuscript/sync_drive.sh" ]]; then
  drive_remote="${DRIVE_REMOTE:-msg}"
  if PATH="$HOME/.local/bin:$PATH" command -v rclone >/dev/null 2>&1 \
     && PATH="$HOME/.local/bin:$PATH" rclone listremotes | grep -qx "${drive_remote}:"; then
    bash "$manuscript/sync_drive.sh"
  fi
fi
