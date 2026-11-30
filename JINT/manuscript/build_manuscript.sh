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
cp "$staging/check/main.pdf" "$manuscript/../JINT_first_draft.pdf"
cp author_review.pdf "$manuscript/../planning/submission/JINT_author_review.pdf"
mv "$staging/JINT_draft_source.zip" "$manuscript/JINT_draft_source.zip"
