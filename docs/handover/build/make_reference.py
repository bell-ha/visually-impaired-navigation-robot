#!/usr/bin/env python3
"""make_reference.py — pandoc 기본 reference.docx 를 교수님 논문 양식으로 고쳐 build/reference.docx 를 만든다.

양식 출처: carbon-aware-scheduler/paper/v3/CAST_JOK_교수님.docx 의 스타일
(mainbody, section, 소절용도, ----표용도----, CAST 3선 표, References, Reference-section,
 Authors, Abstract, IndexTerms) 값을 옮김. 수치는 twip(1/20 pt) 단위.

사용: python3 make_reference.py <pandoc 실행 파일> <출력 reference.docx>
필요: python-docx
"""
import subprocess
import sys
import tempfile
import os

from docx import Document
from docx.enum.section import WD_SECTION
from docx.enum.style import WD_STYLE_TYPE
from docx.enum.text import WD_ALIGN_PARAGRAPH, WD_LINE_SPACING
from docx.oxml import OxmlElement
from docx.oxml.ns import qn
from docx.shared import Pt, Twips, RGBColor

PANDOC = sys.argv[1] if len(sys.argv) > 1 else "pandoc"
OUT = sys.argv[2] if len(sys.argv) > 2 else os.path.join(os.path.dirname(__file__), "reference.docx")

MINCHO = "휴먼명조"
GOTHIC = "HY중고딕"
GOTHIC_HEAD = "HY견고딕"
TITLE_KO = "HY견명조"
BATANG = "바탕"
TIMES = "Times New Roman"
MONO = "Courier New"
MONO_KO = "굴림체"

# 판형 (교수님본 sectPr): 10660 x 14629 twip = 188 x 258 mm
PAGE_W, PAGE_H = 10660, 14629
MARGIN = dict(top=2155, bottom=1021, left=1191, right=1191, header=1438, footer=431)
TEXT_W = PAGE_W - MARGIN["left"] - MARGIN["right"]  # 8278
ABSTRACT_W = 6980  # 교수님본 요약 틀 폭
ABS_SIDE = (TEXT_W - ABSTRACT_W) // 2  # 649


def set_fonts(style, ascii_font, ea_font):
    rpr = style.element.get_or_add_rPr()
    rf = rpr.get_or_add_rFonts()
    for k in list(rf.attrib):
        del rf.attrib[k]
    rf.set(qn("w:ascii"), ascii_font)
    rf.set(qn("w:hAnsi"), ascii_font)
    rf.set(qn("w:cs"), ascii_font)
    rf.set(qn("w:eastAsia"), ea_font)


def para_style(doc, name, base="Normal"):
    styles = doc.styles
    try:
        st = styles[name]
    except KeyError:
        st = styles.add_style(name, WD_STYLE_TYPE.PARAGRAPH)
        st.base_style = styles[base]
        st.quick_style = True
    return st


def char_style(doc, name):
    try:
        return doc.styles[name]
    except KeyError:
        st = doc.styles.add_style(name, WD_STYLE_TYPE.CHARACTER)
        st.quick_style = True
        return st


def fmt(st, *, ascii_font=None, ea_font=None, size=None, bold=None, italic=None,
        align=None, before=None, after=None, line=None, line_rule=None,
        first=None, left=None, right=None, hanging=None, keep_next=None, color=True):
    if ascii_font or ea_font:
        set_fonts(st, ascii_font or TIMES, ea_font or MINCHO)
    f = st.font
    if size is not None:
        f.size = Pt(size)
        # 한글(szCs)도 같은 크기
        rpr = st.element.get_or_add_rPr()
        szcs = rpr.find(qn("w:szCs"))
        if szcs is None:
            szcs = OxmlElement("w:szCs")
            rpr.find(qn("w:sz")).addnext(szcs)
        szcs.set(qn("w:val"), str(int(round(size * 2))))
    if bold is not None:
        f.bold = bold
    if italic is not None:
        f.italic = italic
    if color:
        f.color.rgb = RGBColor(0, 0, 0)
    if st.type != WD_STYLE_TYPE.PARAGRAPH:
        return st
    pf = st.paragraph_format
    if align is not None:
        pf.alignment = align
    if before is not None:
        pf.space_before = Twips(before)
    if after is not None:
        pf.space_after = Twips(after)
    if line is not None:
        pf.line_spacing_rule = line_rule or WD_LINE_SPACING.AT_LEAST
        pf.line_spacing = Twips(line)
    elif line_rule is not None:
        pf.line_spacing_rule = line_rule
    if left is not None:
        pf.left_indent = Twips(left)
    if right is not None:
        pf.right_indent = Twips(right)
    if hanging is not None:
        pf.first_line_indent = Twips(-hanging)
    elif first is not None:
        pf.first_line_indent = Twips(first)
    if keep_next is not None:
        pf.keep_with_next = keep_next
    return st


def drop_theme_colors(st):
    rpr = st.element.rPr
    if rpr is None:
        return
    c = rpr.find(qn("w:color"))
    if c is not None:
        for k in ("w:themeColor", "w:themeShade", "w:themeTint"):
            if qn(k) in c.attrib:
                del c.attrib[qn(k)]


def main():
    with tempfile.TemporaryDirectory() as td:
        base = os.path.join(td, "base.docx")
        with open(base, "wb") as fh:
            fh.write(subprocess.check_output([PANDOC, "--print-default-data-file", "reference.docx"]))
        doc = Document(base)

    # ---------------------------------------------------------------- 문서 기본값
    styles_el = doc.styles.element
    rpr_def = styles_el.find(qn("w:docDefaults")).find(qn("w:rPrDefault")).find(qn("w:rPr"))
    rf = rpr_def.find(qn("w:rFonts"))
    for k in list(rf.attrib):
        del rf.attrib[k]
    rf.set(qn("w:ascii"), TIMES)
    rf.set(qn("w:hAnsi"), TIMES)
    rf.set(qn("w:cs"), TIMES)
    rf.set(qn("w:eastAsia"), BATANG)
    for tag in ("w:sz", "w:szCs"):
        el = rpr_def.find(qn(tag))
        if el is not None:
            el.set(qn("w:val"), "16")
    lang = rpr_def.find(qn("w:lang"))
    if lang is None:
        lang = OxmlElement("w:lang")
        rpr_def.append(lang)
    lang.set(qn("w:val"), "en-US")
    lang.set(qn("w:eastAsia"), "ko-KR")
    ppr_def = styles_el.find(qn("w:docDefaults")).find(qn("w:pPrDefault"))
    if ppr_def is not None:
        sp = ppr_def.find(".//" + qn("w:spacing"))
        if sp is not None:
            sp.getparent().remove(sp)

    # ---------------------------------------------------------------- 판형·여백·꼬리말
    sec = doc.sections[0]
    sec.page_width, sec.page_height = Twips(PAGE_W), Twips(PAGE_H)
    sec.top_margin, sec.bottom_margin = Twips(MARGIN["top"]), Twips(MARGIN["bottom"])
    sec.left_margin, sec.right_margin = Twips(MARGIN["left"]), Twips(MARGIN["right"])
    sec.header_distance, sec.footer_distance = Twips(MARGIN["header"]), Twips(MARGIN["footer"])
    sec.gutter = Twips(0)
    sec.start_type = WD_SECTION.CONTINUOUS
    sp = sec._sectPr
    pgsz = sp.find(qn("w:pgSz"))
    pgsz.set(qn("w:code"), "13")
    for c in sp.findall(qn("w:cols")):
        sp.remove(c)
    cols = OxmlElement("w:cols")
    cols.set(qn("w:space"), "340")
    sp.find(qn("w:pgMar")).addnext(cols)

    footer = sec.footer
    footer.is_linked_to_previous = False
    fp = footer.paragraphs[0]
    for r in list(fp.runs):
        r._r.getparent().remove(r._r)
    fp.alignment = WD_ALIGN_PARAGRAPH.CENTER
    fld = OxmlElement("w:fldSimple")
    fld.set(qn("w:instr"), " PAGE ")
    run = OxmlElement("w:r")
    rpr = OxmlElement("w:rPr")
    sz = OxmlElement("w:sz")
    sz.set(qn("w:val"), "16")
    rpr.append(sz)
    run.append(rpr)
    t = OxmlElement("w:t")
    t.text = "1"
    run.append(t)
    fld.append(run)
    fp._p.append(fld)

    # 본문 예시 문단은 필요 없으므로 비움 (pandoc 은 sectPr·스타일·머리/꼬리말만 씀)
    body = doc.element.body
    for el in list(body):
        if el.tag != qn("w:sectPr"):
            body.remove(el)

    S = doc.styles
    C = WD_ALIGN_PARAGRAPH.CENTER
    J = WD_ALIGN_PARAGRAPH.JUSTIFY
    L = WD_ALIGN_PARAGRAPH.LEFT

    # ---------------------------------------------------------------- 본문 (mainbody)
    fmt(S["Normal"], ascii_font=MINCHO, ea_font=MINCHO, size=8)
    for name in ("Body Text", "First Paragraph"):
        fmt(S[name], ascii_font=MINCHO, ea_font=MINCHO, size=8, align=J, before=0, after=0,
            line=257, first=161)
    fmt(S["Compact"], ascii_font=MINCHO, ea_font=MINCHO, size=8, before=0, after=0, line=257, first=0)
    fmt(S["Block Text"], ascii_font=MINCHO, ea_font=MINCHO, size=8, before=60, after=60, left=284,
        right=284, first=0)
    fmt(S["Footnote Text"], ascii_font=MINCHO, ea_font=MINCHO, size=7)

    # ---------------------------------------------------------------- 제목 (section / 소절용도)
    fmt(S["Heading 1"], ascii_font=GOTHIC, ea_font=GOTHIC, size=9, bold=False, italic=False,
        align=L, before=240, after=80, keep_next=True)
    for name in ("Heading 2", "Heading 3", "Heading 4", "Heading 5"):
        fmt(S[name], ascii_font=TIMES, ea_font=BATANG, size=9, bold=False, italic=False,
            align=L, before=240, after=80, keep_next=True)
    for name in ("Heading 1", "Heading 2", "Heading 3", "Heading 4", "Heading 5"):
        drop_theme_colors(S[name])
        S[name].paragraph_format.first_line_indent = Twips(0)

    # ---------------------------------------------------------------- 캡션 (----표용도----: 가운데)
    fmt(para_style(doc, "Caption"), ascii_font=TIMES, ea_font=MINCHO, size=8, bold=False, italic=False,
        align=C, before=60, after=160, line=233, line_rule=WD_LINE_SPACING.AT_LEAST, first=0)
    fmt(S["Image Caption"], align=C, before=60, after=200, italic=False, first=0)
    fmt(S["Table Caption"], align=C, before=160, after=60, italic=False, keep_next=True, first=0)
    for name in ("Figure", "Captioned Figure"):
        fmt(S[name], align=C, before=160, after=0, keep_next=True, first=0)

    # ---------------------------------------------------------------- 코드
    fmt(para_style(doc, "Source Code"), ascii_font=MONO, ea_font=MONO_KO, size=7.5, align=L, before=40,
        after=40, first=0, line_rule=WD_LINE_SPACING.SINGLE, left=200)
    fmt(char_style(doc, "Verbatim Char"), ascii_font=MONO, ea_font=MONO_KO)

    # ---------------------------------------------------------------- 표 (격자: 가로줄·세로줄 모두, 머리 행 굵게 + 옅은 회색)
    tstyle = S["Table"].element
    for el in list(tstyle):
        if el.tag in (qn("w:tblPr"), qn("w:tblStylePr"), qn("w:rPr"), qn("w:pPr"), qn("w:trPr"), qn("w:tcPr")):
            tstyle.remove(el)

    def x(tag, **attrs):
        e = OxmlElement(tag)
        for k, v in attrs.items():
            e.set(qn("w:" + k), v)
        return e

    ppr = x("w:pPr")
    ppr.append(x("w:spacing", before="0", after="0", line="240", lineRule="auto"))
    trpr_rpr = x("w:rPr")
    trpr_rpr.append(x("w:rFonts", ascii=TIMES, hAnsi=TIMES, cs=TIMES, eastAsia=MINCHO))
    trpr_rpr.append(x("w:sz", val="15"))
    trpr_rpr.append(x("w:szCs", val="15"))
    tblpr = x("w:tblPr")
    tblpr.append(x("w:jc", val="center"))
    borders = x("w:tblBorders")
    for side in ("top", "left", "bottom", "right", "insideH", "insideV"):
        borders.append(x("w:" + side, val="single", sz="4", space="0", color="000000"))
    tblpr.append(borders)
    mar = x("w:tblCellMar")
    mar.append(x("w:top", w="20", type="dxa"))
    mar.append(x("w:left", w="80", type="dxa"))
    mar.append(x("w:bottom", w="20", type="dxa"))
    mar.append(x("w:right", w="80", type="dxa"))
    tblpr.append(mar)
    tcpr = x("w:tcPr")
    tcpr.append(x("w:vAlign", val="center"))
    first = x("w:tblStylePr", type="firstRow")
    frpr = x("w:rPr")
    frpr.append(x("w:b"))
    frpr.append(x("w:bCs"))
    first.append(frpr)
    first.append(x("w:tblPr"))
    ftr = x("w:trPr")
    ftr.append(x("w:tblHeader"))
    first.append(ftr)
    ftc = x("w:tcPr")
    ftc.append(x("w:shd", val="clear", color="auto", fill="EBEBEB"))
    ftc.append(x("w:vAlign", val="center"))
    first.append(ftc)
    # 스키마 순서: name, basedOn, ..., pPr, rPr, tblPr, trPr, tcPr, tblStylePr
    for el in (ppr, trpr_rpr, tblpr, tcpr, first):
        tstyle.append(el)

    # ---------------------------------------------------------------- SoNA 전용 스타일
    fmt(para_style(doc, "SoNA Table Text"), ascii_font=TIMES, ea_font=MINCHO, size=7.5, align=L, before=0, after=0,
        line=200, line_rule=WD_LINE_SPACING.AT_LEAST, first=0)
    fmt(para_style(doc, "SoNA Title"), ascii_font=TIMES, ea_font=TITLE_KO, size=16, align=C,
        before=0, after=0, line=400, line_rule=WD_LINE_SPACING.AT_LEAST, first=0)
    fmt(para_style(doc, "SoNA Author"), ascii_font=TIMES, ea_font=MINCHO, size=11, align=C,
        before=200, after=320, first=0)
    fmt(char_style(doc, "SoNA Affiliation"), size=9)
    fmt(para_style(doc, "SoNA Abstract KO"), ascii_font=BATANG, ea_font=BATANG, size=7.5, align=J,
        before=20, after=0, first=202, left=ABS_SIDE, right=ABS_SIDE)
    fmt(char_style(doc, "SoNA Abstract Head"), ascii_font=GOTHIC_HEAD, ea_font=GOTHIC_HEAD, size=7.5, bold=True)
    fmt(para_style(doc, "SoNA Keywords KO"), ascii_font=BATANG, ea_font=BATANG, size=7.5, align=J,
        before=0, after=0, left=ABS_SIDE + 800, hanging=600, right=ABS_SIDE)
    fmt(para_style(doc, "SoNA Abstract EN"), ascii_font=TIMES, ea_font=BATANG, size=9, align=J,
        before=200, after=0, first=202, left=ABS_SIDE, right=ABS_SIDE)
    fmt(char_style(doc, "SoNA Abstract Label"), bold=True, italic=True)
    fmt(para_style(doc, "SoNA Keywords EN"), ascii_font=TIMES, ea_font=BATANG, size=9, align=J,
        before=0, after=440, left=ABS_SIDE + 1200, hanging=998, right=ABS_SIDE)
    fmt(para_style(doc, "SoNA Reference Heading"), ascii_font=TIMES, ea_font=BATANG, size=9, align=C,
        before=240, after=80, keep_next=True, first=0)
    fmt(para_style(doc, "SoNA Reference"), ascii_font=TIMES, ea_font=BATANG, size=8, align=J,
        before=0, after=0, left=425, hanging=425)
    # 1단 영역(10장~끝): 본문 9pt, 줄 간격 15pt(최소), 문단 뒤 3pt — postprocess_docx.py 가 구역별로 바꿔 씀
    fmt(para_style(doc, "SoNA Body Text 1col", base="Body Text"), size=9, line=300, after=60, first=181)
    fmt(para_style(doc, "SoNA First Paragraph 1col", base="First Paragraph"), size=9, line=300, after=60, first=181)
    fmt(para_style(doc, "SoNA Compact 1col", base="Compact"), size=9, line=290, after=30)
    fmt(para_style(doc, "SoNA Block Text 1col", base="Block Text"), size=9, line=300)
    fmt(para_style(doc, "SoNA Table Text 1col", base="SoNA Table Text"), size=8, line=220)
    fmt(para_style(doc, "SoNA Heading 1 1col", base="Heading 1"), size=11, before=320, after=120)
    fmt(para_style(doc, "SoNA Heading 2 1col", base="Heading 2"), size=10, before=280, after=100)
    fmt(para_style(doc, "SoNA Heading 3 1col", base="Heading 3"), size=9.5, before=200, after=80)
    for name in ("SoNA Heading 1 1col", "SoNA Heading 2 1col", "SoNA Heading 3 1col"):
        drop_theme_colors(S[name])
    fmt(para_style(doc, "SoNA Section Break"), size=1, before=0, after=0, line=20,
        line_rule=WD_LINE_SPACING.EXACTLY, first=0)

    doc.core_properties.title = ""
    doc.core_properties.author = ""
    doc.save(OUT)
    print("reference.docx ->", OUT)


if __name__ == "__main__":
    main()
