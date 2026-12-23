# 인수인계서 빌드 (교수님 논문 양식)

`SoNA_인수인계서.md` 하나에서 `.tex`·`.pdf`·`.docx`를 만든다. 작성 규칙은 `CONVENTIONS`(YAML 제목 블록, `::: onecolumn` 전환, 캡션 `한글 | English`)를 따른다.

```bash
cd docs/handover && ./build/build.sh                  # SoNA_인수인계서.{tex,pdf,docx}
cd docs/handover && ./build/build.sh build/sample.md  # 시험용 견본 (산출물은 build/ 에 생김)
```

- **장마다 새 쪽**: 레벨 1 제목(`# 2. …`, `# 부록 A. …`, `# 참 고 문 헌`)은 자동으로 새 쪽에서 시작한다(첫 장만 요약 아래 같은 쪽). 2단 영역은 새 쪽에서 다시 2단, docx 는 제목 문단에 '앞에서 쪽 나누기'.
- **넓은 그림·표**: 2단 영역에서 `![그림 n … | Fig. n …](경로){.wide width=100%}`, 표는 캡션 끝에 `Table: 표 n … | Table n … {.wide}` 처럼 `.wide` 를 붙이면 두 단 전체 폭(146 mm)으로 쪽 맨 위에 놓인다(논문 관례). docx 는 그 자리에 연속 구역 나누기로 전체 폭(Word 에서 위치를 손으로 옮길 수 있음). 1단 영역에서는 `.wide` 를 무시한다.
  PDF 자리 규칙(`place=` 로 바꿈):

  | place | 자리 | 기본값 |
  |---|---|---|
  | `chapter` | 장 첫 쪽 맨 위(장 제목 위), 그 자리 | 장의 첫 넓은 그림·표 |
  | `early` | 장 첫 2단 구간 맨 앞에서 figure*/table* 로 정의 → 장 둘째 쪽 맨 위 | 둘째 |
  | `top` | 쓴 자리에서 figure*/table* → 쓴 쪽의 다음 쪽 맨 위 | 셋째부터 |
  | `here` | 쓴 자리에 전체 폭(2단을 잠시 끊음) | — |

  figure* 는 정의된 쪽이 아니라 다음 쪽 위로만 가므로, 장 글이 먼저 끝나면 그림만 있는 쪽이 생긴다. 빌드가 이를 찾아 `경고: 장 글이 끝난 뒤 쪽에 놓인 넓은 그림·표` 로 알려 주면, 그 그림에 `place=here`(장 끝 그림) 또는 `place=early` 를 준다. 지금 원고: 그림 6·표 11 `here`, 그림 13 `early`, 표 9 `chapter`(표 번호 순서를 지키려고).
- **표**: 격자(가로줄·세로줄 0.4pt), 머리 행 굵게 + 옅은 회색(`sonahead`, gray 0.92). 열 폭은 내용 길이로 자동 계산하거나 캡션 끝 `{widths="30,14,32,24"}` 로 준다. 칸 안 코드는 PDF 에서 `/` `,` 뒤(그래도 길면 `_` `=` 뒤)에서 줄바꿈. 1단 영역 표는 longtable(쪽 넘김, 머리 행 반복; 캡션은 첫 머리 안).
- **1단 영역(10장~끝)**: 한 줄이 146 mm 라 본문 9pt·줄 간격 15pt·문단 사이 3pt, 표 8pt, 캡션 8.5pt, 코드 7.5pt, 장·절 제목 11pt·10pt(`template.tex` 의 `\sonaonecolumn`). docx 는 `postprocess_docx.py` 가 1단 구역 문단을 `SoNA … 1col` 스타일로 바꾼다. 2단 영역(1~9장)은 교수님 양식 그대로.

## 필요한 것
- pandoc 3.x, tectonic(XeLaTeX, 첫 실행 때 패키지 내려받음), fontconfig(`fc-query`, `make_glyphs.py`에서만 씀)
- python-docx: `$PYTHON` → `build/.venv` → `python3` 순서로 찾고, 없으면 `build/.venv`를 만들어 설치한다(인터넷 필요, git에서는 무시됨). 직접 설치하려면 `python3 -m pip install --user python-docx`.
- 서체: 휴먼명조(Humanist Mincho), Times New Roman, Apple SD Gothic Neo, Apple Symbols, Menlo

## 파일
| 파일 | 역할 |
|---|---|
| `build.sh` | 빌드. 끝에 tectonic 로그의 `Missing character`·`Overfull` 개수, 장별 시작 쪽(PDF), 그림만 있는 쪽 경고를 찍는다 |
| `sona.lua` | pandoc 필터: 제목 블록, 목차, 2단→1단, 장마다 새 쪽, 넓은 그림·표(`place=`), 두 줄 캡션, 격자 표·열 폭(`widths=`)·그림·코드, 참고문헌, PDF 글리프 폴백 |
| `template.tex` | LaTeX 판형·서체·제목 형식 (서체 이름은 맨 위 `\Sona...`) |
| `glyphs.lua`, `make_glyphs.py` | 서체별 문자 범위표. 서체를 바꾸면 `python3 build/make_glyphs.py` 다시 실행 |
| `reference.docx`, `make_reference.py` | docx 스타일. 고칠 때는 `make_reference.py`를 고치고 다시 생성 |
| `postprocess_docx.py` | docx 구역 나누기(1단 제목 → 2단 연속(넓은 그림·표마다 1단 연속 구역) → 1단 연속), 장 제목 쪽 나누기, 표 격자 테두리·머리 행 회색, 표 칸 7.5pt(1단 8pt), 1단 구역 문단 9pt/15pt |

## 양식 출처
`carbon-aware-scheduler/paper/v3/CAST_JOK_교수님.docx`(스타일 값)와 `CAST_JOK_심사용.pdf`(조판 결과). 판형 188×258 mm, 여백 위 38·아래 18·좌우 21 mm, 단 간격 6 mm, 본문 휴먼명조 8pt(줄 간격 최소 12.85pt, 첫 줄 들여쓰기 161 twip), 장 제목 9pt 고딕, 절 제목 9pt Times/바탕, 표 Times 7.5pt, 참고문헌 Times 8pt 내어쓰기. 교수님본 표는 3선(세로줄 없음)이지만 여기서는 읽기 편하게 격자로 바꿨다.

## 알려진 차이
- **서체(PDF)**: HY중고딕·HY견고딕 → Apple SD Gothic Neo, HY견명조(제목)·바탕(요약, 절 제목 한글) → 휴먼명조. docx 는 원래 이름(HY중고딕·HY견명조·바탕)을 그대로 지정하므로 그 서체가 없는 PC 에서는 Word 가 대체한다(교수님 PDF 도 맑은 고딕으로 대체돼 있음).
- **글리프**: 휴먼명조·Times 에 없는 글자(①, –, •, ≈, ✓ 등)는 PDF 에서 글자 단위로 있는 서체로 바꿔 찍는다. 코드 블록 안은 Menlo.
- **목차**: 교수님 양식에는 없다. 인수인계서라 제목 블록 아래에 넣었다(장·절까지). PDF는 2단 목차 뒤 새 쪽에서 1장, docx는 Word 자동 목차 필드(열 때 갱신을 묻는다).
- **제목 블록**: 교수님 docx 는 2단 구역 안의 고정 틀(frame)이지만, 여기서는 1단 구역(docx)·1단 상자(PDF)로 만든다. 저자·소속 줄이 있다(교수님 심사본은 익명).
- **그림·표 배치**: 2단 영역의 단 폭 그림·표는 떠다니지 않고 쓴 자리에 놓인다(공간이 모자라면 다음 단으로). 전체 폭 그림·표(`.wide`)는 위 '넓은 그림·표' 규칙대로 쪽 맨 위. 장이 끝나는 2단 구간은 좌우 균형 없이 왼쪽 단부터 채운다(multicols*). 1단 영역 그림은 PDF 에서 float.
- **표**: 교수님본은 3선 표지만 격자로 바꿨다(칸 구분). 열 폭은 내용 길이로 자동 계산(pipe table 의 대시 개수는 무시)하거나 `widths=` 로 준다.
- **1단 영역 글자 크기**: 교수님본은 1단도 8pt 이지만, 1단 영역만 9pt·줄 간격 15pt 로 넓혔다.
- **쪽번호**: 꼬리말 가운데, 1부터(교수님 심사본에는 쪽번호 없음).
- **줄바꿈**: PDF 는 어절 단위 우선(꼭 필요할 때만 글자 사이). 낱말 간격이 넓어지는 줄이 있는 것은 교수님본(Word)과 같다.
- docx 는 이 맥에 렌더링 도구가 없어 PDF 로 확인하지 못했다(구조만 python-docx 로 검사). Word 에서 연 모양은 PDF 와 줄바꿈·쪽 나눔이 다를 수 있다.
