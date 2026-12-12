#!/usr/bin/env bash
set -euo pipefail

cd "$(dirname "${BASH_SOURCE[0]}")"
manuscript=$PWD
staging=$(mktemp -d)
trap 'rm -rf -- "$staging"' EXIT

mkdir -p "$staging/source/figures"
cp IJCAS.cls picins.sty orcid_mark.png lectern_range_rows.tex main.tex "$staging/source/"
while IFS= read -r fig; do
  cp "figures/$fig" "$staging/source/figures/"
done < <(python3 -c '
import pathlib, re
text = "\n".join(line.split("%", 1)[0] for line in pathlib.Path("main.tex").read_text().splitlines())
figs = set(re.findall(r"\\includegraphics(?:\[[^\]]*\])?\{([^}]+)\}", text))
figs |= set(re.findall(r"\\biography\{([^}]+)\}", text))
for f in sorted(figs):
    print(f)
')

cd "$staging/source"
zip -qr "$staging/IJCAS_draft_source.zip" ./*
unzip -tq "$staging/IJCAS_draft_source.zip" >/dev/null
unzip -q "$staging/IJCAS_draft_source.zip" -d "$staging/check"

cd "$staging/check"
latexmk -pdf -interaction=nonstopmode -halt-on-error main.tex
if grep -Ei 'LaTeX Warning: (Reference|Citation).*undefined|There were undefined (references|citations)' main.log; then
  echo "Unresolved reference or citation in main.log" >&2
  exit 1
fi
if grep -q 'Overfull \\hbox' main.log; then
  echo "Overfull hbox found in main.log:" >&2
  grep 'Overfull \\hbox' main.log >&2
  exit 1
fi

release_dir=$manuscript/..
archive_dir="$release_dir/이전버전/논문수정내역"
mkdir -p "$archive_dir"

next_version=$(python3 - "$release_dir" "$archive_dir" <<'PY'
import re, sys
from pathlib import Path
nums = []
for d in (Path(p) for p in sys.argv[1:]):
    for p in d.glob("V-lidar_IJCAS_초안_*.pdf"):
        m = re.fullmatch(r"V-lidar_IJCAS_초안_(\d+)\.pdf", p.name)
        if m:
            nums.append(int(m.group(1)))
print(max(nums, default=0) + 1)
PY
)

for old_pdf in "$release_dir"/V-lidar_IJCAS_초안_*.pdf; do
  [[ -e $old_pdf ]] || continue
  mv -- "$old_pdf" "$archive_dir/$(basename -- "$old_pdf")"
done

cp "$staging/check/main.pdf" "$release_dir/V-lidar_IJCAS_초안_${next_version}.pdf"
mv "$staging/IJCAS_draft_source.zip" "$manuscript/IJCAS_draft_source.zip"
echo "Published: $release_dir/V-lidar_IJCAS_초안_${next_version}.pdf"
echo "Source ZIP: $manuscript/IJCAS_draft_source.zip"
