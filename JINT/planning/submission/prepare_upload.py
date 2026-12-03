"""Collect the current JINT files and render the editor letter in a new directory."""

import argparse
from datetime import date
from pathlib import Path
import re
import shutil
import subprocess
import tempfile


def render_letter(markdown, work, submission_date):
    # The letter uses paragraphs, emphasis and Markdown hard breaks in the signature.
    escape = str.maketrans({
        "&": r"\&", "%": r"\%", "$": r"\$", "#": r"\#", "_": r"\_",
        "{": r"\{", "}": r"\}", "~": r"\textasciitilde{}", "^": r"\textasciicircum{}",
    })
    paragraphs = []
    for block in markdown.strip().split("\n\n"):
        lines = []
        for line in block.splitlines():
            hard_break = line.endswith("\\")
            line = line.removesuffix("\\").translate(escape)
            line = re.sub(r"\*([^*]+)\*", r"\\emph{\1}", line)
            lines.append(line + (r"\\" if hard_break else ""))
        paragraphs.append("\n".join(lines))
    if submission_date:
        paragraphs = [p for p in paragraphs if "pending coauthor review" not in p.lower()]
        paragraphs.insert(0, submission_date.strftime("%d %B %Y"))
        paragraphs.insert(paragraphs.index("Sincerely,"),
            "This journal manuscript is unpublished and is under consideration exclusively "
            r"at the Journal of Intelligent \& Robotic Systems. All authors have approved "
            "this version and its submission to the journal, and declare no relevant competing interests.")
    preamble = r"""\documentclass[11pt,a4paper]{article}
\usepackage[T1]{fontenc}
\usepackage[margin=25mm]{geometry}
\usepackage{lmodern}
\pagestyle{empty}
\setlength{\parindent}{0pt}
\setlength{\parskip}{0.8em}
\begin{document}
"""
    (work / "letter.tex").write_text(preamble + "\n\n".join(paragraphs) + "\n\\end{document}\n")
    process = subprocess.run(
        ["pdflatex", "-halt-on-error", "-interaction=nonstopmode", "letter.tex"],
        cwd=work, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
    )
    if process.returncode:
        raise SystemExit(process.stdout[-2500:])


def latest_manuscript_pdf(journal):
    candidates = []
    for path in journal.glob("V-lidar초안_*.pdf"):
        match = re.fullmatch(r"V-lidar초안_(\d+)\.pdf", path.name)
        if match:
            candidates.append((int(match.group(1)), path))
    if candidates:
        return max(candidates, key=lambda item: item[0])[1]
    return journal / "JINT_first_draft.pdf"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path, help="new output directory")
    parser.add_argument("--approved-for-submission", type=date.fromisoformat, metavar="YYYY-MM-DD",
                        help="after all authors approve exclusive submission, date the final letter")
    args = parser.parse_args()
    destination = args.directory.resolve()
    if destination.exists():
        parser.error(f"Choose a new directory. {destination} already exists.")
    here = Path(__file__).resolve().parent
    journal = here.parent.parent
    destination.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=destination.parent) as tmp:
        work = Path(tmp)
        package = work / "upload"
        package.mkdir()
        shutil.copyfile(latest_manuscript_pdf(journal), package / "JINT_manuscript.pdf")
        for source in [journal / "manuscript/JINT_draft_source.zip",
                       journal / "analysis/evidence/ESM_1.pdf", journal / "analysis/evidence/ESM_2.zip"]:
            shutil.copyfile(source, package / source.name)
        render_letter((here / "cover_letter_draft.md").read_text(), work, args.approved_for_submission)
        name = "Cover_letter.pdf" if args.approved_for_submission else "Cover_letter_for_review.pdf"
        shutil.copyfile(work / "letter.pdf", package / name)
        package.rename(destination)
    print(destination)


if __name__ == "__main__":
    main()
