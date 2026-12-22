#!/usr/bin/env bash
# 기술 보고서 빌드: report.md 한 원본에서 report.pdf, report.docx, report.tex 를 만든다.
# 필요: pandoc 3.x, tectonic (PDF), 나눔명조 · 나눔고딕 (macOS 기본 설치가 아님 — '서체 관리자'에서 내려받기),
#       Times New Roman · Menlo (macOS 기본 포함, 다른 OS 는 latex-header.tex 의 대체 서체를 바꿀 것).
# 그림 목록 · 출처 · SVG→PNG 변환은 같은 폴더의 README.md 참조.
# 사용: docs/report 에서 ./build.sh  (tectonic 첫 실행은 패키지를 내려받으므로 네트워크가 필요하다)
set -euo pipefail
cd "$(dirname "$0")"

SRC=report.md
MAINFONT="${MAINFONT:-Nanum Myeongjo}"
SANSFONT="${SANSFONT:-Nanum Gothic}"
MONOFONT="${MONOFONT:-Menlo}"

COMMON=(--from markdown --resource-path=. --number-sections)
LATEX_OPTS=(
  --pdf-engine=tectonic
  --toc --toc-depth=2
  --include-in-header=latex-header.tex
  -V documentclass=article
  -V papersize=a4
  -V fontsize=10pt
  -V geometry:margin=22mm
  -V linestretch=1.3
  -V mainfont="$MAINFONT"
  -V sansfont="$SANSFONT"
  -V monofont="$MONOFONT"
  -V monofontoptions=Scale=0.85
  -V colorlinks=true -V linkcolor=black -V urlcolor=blue
)

echo "[1/3] report.tex"
pandoc "${COMMON[@]}" "${LATEX_OPTS[@]}" -s "$SRC" -o report.tex

echo "[2/3] report.pdf"
pandoc "${COMMON[@]}" "${LATEX_OPTS[@]}" "$SRC" -o report.pdf

echo "[3/3] report.docx"
DOCX_OPTS=(--toc --toc-depth=2)
[ -f reference.docx ] && DOCX_OPTS+=(--reference-doc=reference.docx)
pandoc "${COMMON[@]}" -t docx+native_numbering "${DOCX_OPTS[@]}" "$SRC" -o report.docx

ls -l report.pdf report.docx report.tex
