#!/usr/bin/env bash
# build.sh — SoNA 인수인계서 빌드 (Markdown → .tex/.pdf/.docx, 교수님 논문 양식)
#
#   cd docs/handover && ./build/build.sh                 # SoNA_인수인계서.md
#   cd docs/handover && ./build/build.sh build/sample.md # 시험용 견본
#
# 산출물은 원고와 같은 폴더에 같은 이름으로: <이름>.tex, <이름>.pdf, <이름>.docx
# 그림 경로는 원고 파일이 있는 폴더 기준으로 쓴다.
# 환경 변수: PANDOC, TECTONIC, PYTHON (python-docx 가 설치된 파이썬; 없으면 build/.venv 를 만들어 설치)
set -euo pipefail

BUILD_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SRC="${1:-SoNA_인수인계서.md}"
PANDOC="${PANDOC:-pandoc}"
TECTONIC="${TECTONIC:-tectonic}"

[ -f "$SRC" ] || { echo "원고가 없습니다: $SRC" >&2; exit 1; }
SRC_DIR="$(cd "$(dirname "$SRC")" && pwd)"
BASE="$(basename "$SRC" .md)"

for tool in "$PANDOC" "$TECTONIC"; do
  command -v "$tool" >/dev/null || { echo "필요한 도구가 없습니다: $tool (build/README.md 참고)" >&2; exit 1; }
done

# ---------------------------------------------------------------- python-docx 가 있는 파이썬 찾기
# 순서: $PYTHON → build/.venv → python3. 모두 없으면 build/.venv 를 만들어 python-docx 설치.
find_python() {
  local cand
  for cand in "${PYTHON:-}" "$BUILD_DIR/.venv/bin/python" python3; do
    [ -n "$cand" ] || continue
    command -v "$cand" >/dev/null 2>&1 || continue
    if "$cand" -c 'import docx' >/dev/null 2>&1; then echo "$cand"; return 0; fi
  done
  if [ -n "${PYTHON:-}" ]; then
    echo "PYTHON=$PYTHON 에 python-docx 가 없습니다: $PYTHON -m pip install python-docx" >&2
    return 1
  fi
  echo "python-docx 가 없어 build/.venv 를 만들고 설치합니다 (인터넷 필요)..." >&2
  if python3 -m venv "$BUILD_DIR/.venv" >&2 \
     && "$BUILD_DIR/.venv/bin/python" -m pip install --quiet --disable-pip-version-check python-docx >&2; then
    echo "$BUILD_DIR/.venv/bin/python"; return 0
  fi
  echo "python-docx 설치 실패. 직접 설치하세요: python3 -m pip install --user python-docx" >&2
  echo "  (또는 python-docx 가 있는 파이썬을 PYTHON=/경로/python 으로 지정)" >&2
  return 1
}

READER="markdown+autolink_bare_uris-auto_identifiers"
COMMON=(-f "$READER" --lua-filter "$BUILD_DIR/sona.lua")

cd "$SRC_DIR"
status=0

# ---------------------------------------------------------------- LaTeX → PDF
echo "[1/3] $BASE.tex"
"$PANDOC" "$BASE.md" "${COMMON[@]}" -t latex --template "$BUILD_DIR/template.tex" \
  --syntax-highlighting=none -o "$BASE.tex"

echo "[2/3] $BASE.pdf (tectonic)"
TECTONIC_OUT="$(mktemp)"
if ! "$TECTONIC" --keep-logs "$BASE.tex" >"$TECTONIC_OUT" 2>&1; then
  cat "$TECTONIC_OUT" >&2
  echo "PDF 빌드 실패 (로그: $SRC_DIR/$BASE.log)" >&2
  status=1
else
  missing=$(grep -c 'Missing character' "$BASE.log" || true)
  overfull=$(grep -c '^Overfull' "$BASE.log" || true)
  echo "      Missing character: $missing, Overfull box: $overfull"
  # 회귀 감시: 로그를 지우기 전에 badness 10000 줄과 없는 글꼴 모양(굵은 폴백 글꼴 등) 수
  underfull10k=$(grep -c 'Underfull \\hbox (badness 10000)' "$BASE.log" || true)
  fontshape=$(grep -c 'Font shape .* undefined' "$BASE.log" || true)
  echo "      Underfull hbox (badness 10000): $underfull10k, Font shape undefined: $fontshape"
  # 장별 시작 쪽 (sona.lua 가 레벨 1 제목마다 남긴 SONA-CHAPTER 줄)
  if grep -q '^SONA-CHAPTER ' "$BASE.log"; then
    echo "      장별 시작 쪽:"
    grep '^SONA-CHAPTER ' "$BASE.log" | sed 's/^SONA-CHAPTER \([0-9]*\) /        p.\1  /'
  fi
  # 띄운 넓은 그림·표(figure*/table*)가 그 장 글이 끝난 쪽보다 뒤에 놓였으면 그 쪽은 그림만 있다
  #   → 원고에서 그 그림에 place=here(그 자리) 또는 place=early(장 둘째 쪽 맨 위)를 준다 (README 참고)
  lonely=$(awk '$1=="SONA-END"{end[$3]=$2} $1=="SONA-WIDE"{n++; pg[n]=$2; ch[n]=$3; lb[n]=$4" "$5}
    END{for(i=1;i<=n;i++) if(ch[i] in end && pg[i]+0>end[ch[i]]+0)
          printf "        p.%s  %s (%s장 글은 p.%s에서 끝남)\n", pg[i], lb[i], ch[i], end[ch[i]]}' "$BASE.log")
  if [ -n "$lonely" ]; then
    echo "      경고: 장 글이 끝난 뒤 쪽에 놓인 넓은 그림·표(그림만 있는 쪽):" >&2
    echo "$lonely" >&2
  fi
  if [ "$missing" -gt 0 ]; then
    grep 'Missing character' "$BASE.log" | sort | uniq -c >&2
    echo "      글리프 누락 있음 — 로그 보존: $SRC_DIR/$BASE.log" >&2
  else
    rm -f "$BASE.log"
  fi
fi
rm -f "$TECTONIC_OUT"

# ---------------------------------------------------------------- docx
echo "[3/3] $BASE.docx"
if ! PY="$(find_python)"; then
  echo "docx 를 만들지 못했습니다." >&2
  exit 1
fi
REF="$BUILD_DIR/reference.docx"
[ -f "$REF" ] || "$PY" "$BUILD_DIR/make_reference.py" "$PANDOC" "$REF"
TMP_DIR="$(mktemp -d)"
trap 'rm -rf "$TMP_DIR"' EXIT
TMP_DOCX="$TMP_DIR/pandoc.docx"
"$PANDOC" "$BASE.md" "${COMMON[@]}" -t docx --reference-doc "$REF" -o "$TMP_DOCX"
"$PY" "$BUILD_DIR/postprocess_docx.py" "$TMP_DOCX" "$BASE.docx"

if [ $status -eq 0 ]; then
  echo "완료: $SRC_DIR/$BASE.{tex,pdf,docx}"
else
  echo "일부 실패 (위 메시지 참고)" >&2
fi
exit $status
