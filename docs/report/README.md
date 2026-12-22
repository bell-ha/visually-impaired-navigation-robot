# 기술 보고서 빌드

`report.md` 한 원본에서 `report.pdf` · `report.docx` · `report.tex` 를 만든다. 고칠 때는 `report.md` 만 고치고 다시 빌드한다(숫자는 `docs/FACTS.md` 를 따른다).

```bash
cd docs/report && ./build.sh
```

## 필요한 것

| 도구 | 용도 | 설치 (macOS) |
|---|---|---|
| pandoc 3.x | md → tex · pdf · docx | `brew install pandoc` |
| tectonic | PDF 엔진 (첫 실행 때 TeX 패키지를 내려받으므로 네트워크 필요) | `brew install tectonic` |
| 나눔명조 · 나눔고딕 | 본문 · 제목 서체 | **macOS 기본 설치가 아니다.** '서체 관리자'(Font Book)에서 검색해 내려받거나 네이버 나눔글꼴을 설치한다 |
| Times New Roman | 나눔명조에 없는 글자(− ü í é °) 대체 | macOS 기본 포함. 다른 OS 에서는 `latex-header.tex` 의 `\fallbacklatin` 을 있는 서체로 바꾼다 |
| Menlo | 코드 글꼴 | macOS 기본 포함 |

서체는 환경 변수로 바꿀 수 있다: `MAINFONT="..." SANSFONT="..." MONOFONT="..." ./build.sh`.

PDF 쪽 배치는 `latex-header.tex` 가 정한다. 그림은 고정 배치([H])가 아니라 가까운 쪽 위·아래로 떠다니게 해 두었다(고정하면 큰 그림 앞 쪽 아래가 크게 빈다).

## 그림 (`figures/`)

| 파일 | 보고서 그림 | 출처 |
|---|---|---|
| `quadrant.png` | 1. 선행 연구 구도 | 직접 그림 `src/quadrant.svg` |
| `trust-boundary.png` | 2. 신뢰 경계 | 직접 그림 `src/trust.svg` |
| `handle.jpg` | 3. 손잡이 | 최종 발표 덱 그림 |
| `architecture.png` | 4. 프로세스와 명령 경로 | 직접 그림 `src/arch.svg` |
| `state-machine.png` | 5. 상태 기계 | 직접 그림 `src/state.svg` |
| `footprint.png` | 6. 사용자 포함 footprint | 직접 그림 `src/footprint.svg` |
| `flow.png` | 7. 보행 흐름 주행 | 직접 그림 `src/flow.svg` |
| `elevator.png` | 8. 대표 시나리오와 여섯 단계 | 직접 그림 `src/elevator.svg` |
| `vlm-buttons.jpg` | 9. VLM 버튼 판정 | 최종 발표 덱 그림 |
| `lit-pair.jpg` | 10. 점등 전후 사진 | 최종 발표 덱 그림(사진 두 장을 나란히 붙임) |
| `floor-maps.png` | 11. 층별 지도와 호실 | 최종 발표 덱 그림 |
| `lit-results.png` | 12. 승강장 누르기 21회 밝은 화소 비율 | 최종 발표 덱 그림 |

최종 발표 덱은 `files/발표자료/20261217_최종발표.pptx` 이다.

직접 그린 그림은 `figures/src/*.svg` 가 원본이고, PNG 는 SVG 크기의 2배(가로 1800~2000 px)로 변환한 것이다. SVG 글꼴은 `Apple SD Gothic Neo` 라 macOS 에서 변환해야 글자가 같게 나온다. 예:

```bash
brew install librsvg
rsvg-convert -z 2 figures/src/arch.svg -o figures/architecture.png
```

SVG 를 고치면 PNG 를 다시 만들고 `./build.sh` 를 다시 돌린다.
