#!/usr/bin/env python3
"""make_glyphs.py — PDF 글리프 폴백용 문자 범위표(glyphs.lua)를 만든다.

sona.lua 는 U+3000 미만 글자마다 '휴먼명조와 Times 둘 다 있으면 그대로, 아니면 있는 서체로'
감싼다(순서: 휴먼명조 → Times New Roman → Apple SD Gothic Neo → Apple Symbols).
template.tex 의 서체를 바꾸면 이 스크립트를 다시 돌린다. 필요: fontconfig(fc-query).

사용: python3 make_glyphs.py [출력=glyphs.lua]
"""
import os
import subprocess
import sys

FONTS = [  # (키, 파일, ttc 색인) — template.tex 의 \Sona... 서체와 맞출 것
    ("mincho", os.path.expanduser("~/Library/Fonts/휴먼명조-WordReady.ttf"), 0),
    ("times", "/System/Library/Fonts/Supplemental/Times New Roman.ttf", 0),
    ("gothic", "/System/Library/Fonts/AppleSDGothicNeo.ttc", 0),
    ("symbols", "/System/Library/Fonts/Apple Symbols.ttf", 0),
]
LIMIT = 0x3000  # 그 위(한글·한자·CJK 부호)는 kotex 가 처리


def ranges(path, index):
    out = subprocess.check_output(["fc-query", "--index", str(index), "--format", "%{charset}", path], text=True)
    rs = []
    for tok in out.split():
        a, _, b = tok.partition("-")
        s, e = int(a, 16), int(b or a, 16)
        if s < LIMIT:
            rs.append((s, min(e, LIMIT - 1)))
    return rs


def main():
    dst = sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.dirname(os.path.abspath(__file__)), "glyphs.lua")
    lines = ["-- glyphs.lua — make_glyphs.py 가 만든 파일(직접 고치지 말 것). 서체별 U+3000 미만 문자 범위.", "return {"]
    for key, path, idx in FONTS:
        rs = ranges(path, idx)
        lines.append(f"  {key} = {{")
        row = "   "
        for s, e in rs:
            item = f" {{0x{s:X},0x{e:X}}},"
            if len(row) + len(item) > 100:
                lines.append(row)
                row = "   "
            row += item
        lines.append(row)
        lines.append("  },")
    lines.append("}")
    with open(dst, "w", encoding="utf-8") as fh:
        fh.write("\n".join(lines) + "\n")
    print("glyphs.lua ->", dst)


if __name__ == "__main__":
    main()
