# 통합 인수인계서 작성 규칙 (양식 담당·본문 담당 공통)

## 위치
- 저장소: /Users/jongha/Desktop/GitHub/visually-impaired-navigation-robot
- 결과 폴더: `docs/handover/`
  - `SoNA_인수인계서.md` — 단일 원본 (본문 담당이 씀)
  - `figures/` — 문서에 쓰는 그림만 (본문 담당이 골라 복사)
  - `build/` — 빌드 도구 (양식 담당이 만듦): `build.sh`, pandoc Lua 필터, `reference.docx`, LaTeX 템플릿, docx 후처리 스크립트
  - 산출물: `SoNA_인수인계서.pdf`, `SoNA_인수인계서.docx`, `SoNA_인수인계서.tex`
- 빌드 명령: `cd docs/handover && ./build/build.sh`

## 양식 (교수님 논문 양식 — carbon-aware-scheduler/paper/v3/CAST_JOK_교수님.docx 에서 추출)
- 판형 188 × 258 mm, 여백 위 38 · 아래 18 · 좌 21 · 우 21 mm, 머리말 거리 25.4 mm, 꼬리말 7.6 mm.
- 제목 블록(1단, 전체 폭): 한글 제목 16pt 가운데 → 영문 제목 괄호 → 저자(11pt 가운데, 아래 16pt) → **요  약** 단락(본문 앞에 굵은 "요  약" 머리, 9pt 굵은 스타일 아님 — 교수님본: 머리 "요  약"은 HY견고딕 7.5pt, 본문 양쪽정렬) → `키워드 : …` → **Abstract** 단락(영문) → `Key words : …`.
- 본문 영역 A (1~9장): **2단**, 단 간격 340 twip(6 mm).
- 본문 영역 B (10장부터 끝, 운영 매뉴얼·부록·참고문헌): **1단**. 서체는 같고, 한 줄이 길어(146 mm) 읽기 편하게 본문 9pt·줄 간격 15pt·문단 사이 3pt, 표 8pt, 캡션 8.5pt, 제목은 한 단계 크게(장 11pt, 절 10pt).
- 본문: 휴먼명조(Humanist Mincho) 8pt, 양쪽 정렬, 첫 줄 들여쓰기 약 0.28 cm, 줄 간격 고정 약 12.85pt.
- 장 제목: HY중고딕 9pt(없으면 고딕 계열 대체), 앞 12pt 뒤 4pt, 형식 `1. 서론`.
- 절 제목: 9pt, 앞 12pt 뒤 4pt, 형식 `3.1 문제 정의`, `4.1.1 …`.
- 그림: 그림 아래 캡션 두 줄 가운데 — `그림 1 한글 설명` / `Fig. 1 English caption`.
- 표: 표 위 캡션 두 줄 가운데 — `표 1 한글 설명` / `Table 1 English caption`. 표 글씨 7.5pt(1단 영역 8pt), **격자**(가로줄·세로줄 모두 있는 칸 구분), 머리 행 굵게 + 옅은 회색 바탕.
- 참고문헌: 머리 `참 고 문 헌`(9pt 가운데), 항목 8pt, IEEE식 번호 [1], 본문 인용 [1].
- 쪽번호: 꼬리말 가운데.

## Markdown 작성 규칙 (본문 담당이 지키고, 양식 담당의 Lua 필터가 처리)
1. YAML 머리:
   ```yaml
   ---
   title-ko: "SoNA: 사회적 규범 인식 기반 실내 자율 안내 로봇 시스템"
   title-en: "SoNA: A Social Norm-Aware Indoor Navigation Assistant with Autonomous Elevator Riding for Blind Users"
   author: "이종하"
   affiliation: "단국대학교"
   date: "2026. 12."
   abstract-ko: |
     (요약 한 단락)
   keywords-ko: "시각장애인 안내 로봇, 엘리베이터 자율 탑승, 보행 흐름 주행, 사용자 확정, 인수인계"
   abstract-en: |
     (Abstract one paragraph)
   keywords-en: "Guide robot, Visually impaired, Autonomous elevator riding, Social navigation, Handover"
   ---
   ```
2. 제목에 번호를 직접 쓴다(자동 번호 끔): `# 1. 개요`, `## 1.1 문제`, `### 1.1.1 …`. 부(部) 구분 제목은 쓰지 않는다.
3. 1단 전환 표지: 10장 제목 바로 앞 줄에 정확히 다음 세 줄을 둔다.
   ```
   ::: onecolumn
   :::
   ```
   (빈 div. 필터가 LaTeX에서는 2단 끝·1단 시작, docx에서는 구역 나누기로 바꾼다.)
4. 그림: `![그림 3 손잡이 구성 | Fig. 3 Handle layout](figures/handle.jpg){width=80%}` — 캡션 안의 ` | ` 로 한·영을 나눈다. 번호는 직접 쓴다(문서 전체에서 1부터 차례로). 2단 영역 그림은 단 폭 기준 width를 쓴다(보통 100%).
   - 2단 영역의 두 단 폭 그림·표는 `{.wide}`. 쪽 맨 위가 원칙이고 PDF 자리는 `place=` 로 바꿀 수 있다: `chapter`(장 첫 쪽 맨 위, 장의 첫 넓은 그림 기본값) · `early`(장 둘째 쪽 맨 위, 둘째 기본값) · `top`(쓴 쪽의 다음 쪽 맨 위, 셋째부터 기본값) · `here`(쓴 자리에 전체 폭). 빌드가 "그림만 있는 쪽"을 경고하면 그 그림에 `place=here` 나 `place=early` 를 준다(`build/README.md`).
5. 표: 표 바로 위에 `Table: 표 2 Nav2 설정 변경 | Table 2 Nav2 parameter changes` 형식 캡션(pandoc 문법상 표 아래에 써도 됨 — 필터가 위로 올림). pipe table 사용. 2단 영역 표는 열 3개 이하, 칸 글은 짧게.
   - 캡션 끝 `{...}` 에 속성을 줄 수 있다: `{.wide}` 2단 영역에서 두 단 폭(그림의 `.wide` 와 같은 자리 규칙), `widths="30,14,32,24"` 열 폭 비율(합은 아무 값, 열 수와 개수가 같아야 함; 없으면 내용 길이로 자동).
   - 칸 안의 코드(`` `/토픽/이름` ``)는 PDF 에서 `/` `,` 뒤(그래도 길면 `_` `=` 뒤)에서 줄이 바뀐다. 긴 이름 열은 따로 두고 widths 로 폭을 준다.
6. 코드 블록(명령어)은 10장 이후(1단 영역)에서만 쓴다.
7. 참고문헌: 마지막에 `# 참 고 문 헌` 머리 아래 번호 목록 `[1] 저자, "제목," 학술지/학회, Vol., No., pp., 연도. DOI` — 본문 인용은 `[1]`.
8. 강조는 최소화. 굵게는 정의어 정도만. 이모지 금지.

## 문체
- 한국어 학술 문체(~다). 짧고 정확하게. 같은 사실 반복 금지. 늘려 쓰지 않는다.
- 숫자는 `docs/FACTS.md` 기준. 시뮬레이션·실기 구분 명확히.
- 공개 저장소: 인터뷰 참가자 신원, 지도교수 이름, 비밀키, 얼굴 사진 금지.
