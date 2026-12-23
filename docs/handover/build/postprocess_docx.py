#!/usr/bin/env python3
"""postprocess_docx.py — pandoc 이 만든 docx 를 교수님 양식의 구역 구성으로 고친다.

sona.lua 는 docx 에 표지 문단만 넣는다:
  [[SONA-SECT:title]]      제목 블록 끝 → 여기까지 1단 구역
  [[SONA-SECT:onecolumn]]  2단 본문 끝 → 여기까지 2단 구역(연속), 이후 끝까지 1단(연속)
  [[SONA-SECT:widestart]]  2단 영역 넓은 그림 앞 → 여기까지 2단 구역(연속), 그림은 1단(연속)
  [[SONA-SECT:wideend]]    넓은 그림 뒤 → 여기까지 1단 구역(연속), 이후 다시 2단(연속)
  [[SONA-SECT:pagebreak]]  레벨 1 제목 앞 → 다음 문단에 '앞에서 쪽 나누기'(pageBreakBefore)

이 스크립트가 하는 일
  0. pagebreak 표지를 지우고 바로 다음 문단(장 제목)에 pageBreakBefore 를 켠다.
  1. 나머지 표지 문단을 구역 나누기(sectPr)로 바꾼다. sectPr 는 바로 앞 문단에 붙이고 표지 문단은 지운다
     (앞이 표면 빈 1pt 문단으로 남김). 구역마다 판형·여백·꼬리말(쪽번호)을 마지막 구역에서 복사.
       구역 1: 제목 블록, 1단
       구역 2: 본문 1~9장, 2단(간격 340 twip), 연속 구역 (넓은 그림마다 1단 연속 구역이 끼어듦)
       구역 3: 10장~끝, 1단, 연속 구역  (onecolumn 표지가 없으면 구역 2가 문서 끝까지)
  2. 2단 구역 안의 표(그림 틀 포함) 열 격자를 단 폭으로 줄인다.
  3. 표: 가운데 정렬, 격자 테두리(가로줄·세로줄 모두 0.5pt)를 표마다 직접 지정(표 스타일을 무시하는
     프로그램 대비), 머리 행은 옅은 회색 바탕 + 굵게. 칸 문단은 'SoNA Table Text'(7.5pt, 1단 구역은 8pt).
  4. 1단 구역(10장~끝) 문단을 '... 1col' 스타일로: 본문 9pt, 줄 간격 15.5pt, 문단 뒤 3.5pt, 제목 한 단계 크게.
  5. 문서 속성 제목을 한글 제목으로.

사용: python3 postprocess_docx.py 입력.docx 출력.docx
필요: python-docx
"""
import copy
import sys

from docx import Document
from docx.oxml import OxmlElement
from docx.oxml.ns import qn

MARK = "[[SONA-SECT:"
COL_SPACE = "340"
COL_WIDTH = (10660 - 1191 - 1191 - 340) // 2  # 2단 단 폭 3969 twip (70 mm)
# sectPr 안에서 cols 뒤에 와야 하는 요소들 (스키마 순서)
AFTER_COLS = [qn(t) for t in ("w:formProt", "w:vAlign", "w:noEndnote", "w:titlePg", "w:textDirection",
                              "w:bidi", "w:rtlGutter", "w:docGrid", "w:printerSettings", "w:sectPrChange")]
TYPE_BEFORE = [qn(t) for t in ("w:pgSz", "w:pgMar", "w:paperSrc", "w:pgBorders", "w:lnNumType",
                               "w:pgNumType", "w:cols")]


def set_cols(sect, num):
    for c in sect.findall(qn("w:cols")):
        sect.remove(c)
    cols = OxmlElement("w:cols")
    cols.set(qn("w:num"), str(num))
    cols.set(qn("w:space"), COL_SPACE)
    for child in sect:
        if child.tag in AFTER_COLS:
            child.addprevious(cols)
            break
    else:
        sect.append(cols)


def set_type(sect, val):
    for t in sect.findall(qn("w:type")):
        sect.remove(t)
    if val is None:
        return
    t = OxmlElement("w:type")
    t.set(qn("w:val"), val)
    for child in sect:
        if child.tag in TYPE_BEFORE:
            child.addprevious(t)
            break
    else:
        sect.append(t)


def para_text(p):
    return "".join(t.text or "" for t in p.iter(qn("w:t")))


def style_id(doc, name):
    try:
        return doc.styles[name].style_id
    except KeyError:
        return None


def main(src, dst):
    doc = Document(src)
    body = doc.element.body
    final = body.find(qn("w:sectPr"))
    if final is None:
        sys.exit("postprocess_docx: 마지막 sectPr 가 없습니다 (reference.docx 확인)")
    for p in final.findall(qn("w:pgNumType")):
        final.remove(p)
    template = copy.deepcopy(final)
    marker_style = style_id(doc, "SoNA Section Break")

    # 0. 장 앞 쪽 나누기: 표지 지우고 다음 문단에 pageBreakBefore
    for p in [p for p in body.iter(qn("w:p")) if para_text(p) == MARK + "pagebreak]]"]:
        nxt = p.getnext()
        p.getparent().remove(p)
        if nxt is None or nxt.tag != qn("w:p"):
            continue
        ppr = nxt.find(qn("w:pPr"))
        if ppr is None:
            ppr = OxmlElement("w:pPr")
            nxt.insert(0, ppr)
        for old in ppr.findall(qn("w:pageBreakBefore")):
            ppr.remove(old)
        pb = OxmlElement("w:pageBreakBefore")
        # pPr 순서: pStyle, keepNext, keepLines, pageBreakBefore, ...
        anchor = None
        for tag in ("w:pStyle", "w:keepNext", "w:keepLines"):
            el = ppr.find(qn(tag))
            if el is not None:
                anchor = el
        if anchor is not None:
            anchor.addnext(pb)
        else:
            ppr.insert(0, pb)

    markers = [p for p in body.iter(qn("w:p")) if para_text(p).startswith(MARK)]
    kinds = [para_text(p)[len(MARK):].rstrip("]") for p in markers]

    # 1. 구역 나누기. cur = 지금 구역의 단 수, sect_cols = 구역별 단 수(문서 순서)
    cur = 1 if kinds and kinds[0] == "title" else 2
    sect_cols = []
    onecol_anchor = None  # 1단 영역(10장~끝)이 시작되기 바로 앞 요소
    first = True
    for p, kind in zip(markers, kinds):
        if kind == "title":
            ends, after = 1, 2
        elif kind == "onecolumn":
            ends, after = cur, 1
        elif kind == "widestart":
            ends, after = cur, 1
        elif kind == "wideend":
            ends, after = 1, 2
        else:
            continue
        sect = copy.deepcopy(template)
        set_cols(sect, ends)
        if first:
            set_type(sect, None)  # 첫 구역
            pg = OxmlElement("w:pgNumType")
            pg.set(qn("w:start"), "1")
            sect.find(qn("w:cols")).addprevious(pg)
            first = False
        else:
            set_type(sect, "continuous")
        sect_cols.append(ends)
        cur = after
        prev = p.getprevious()
        if (prev is not None and prev.tag == qn("w:p")
                and prev.find(qn("w:pPr") + "/" + qn("w:sectPr")) is None and not para_text(prev).startswith(MARK)):
            target = prev
            body.remove(p)
        else:
            target = p
            for r in list(p):
                if r.tag != qn("w:pPr"):
                    p.remove(r)
        if kind == "onecolumn":
            onecol_anchor = target
        ppr = target.find(qn("w:pPr"))
        if ppr is None:
            ppr = OxmlElement("w:pPr")
            target.insert(0, ppr)
        if target is p and marker_style:
            ps = OxmlElement("w:pStyle")
            ps.set(qn("w:val"), marker_style)
            ppr.insert(0, ps)
        change = ppr.find(qn("w:pPrChange"))
        if change is not None:
            change.addprevious(sect)
        else:
            ppr.append(sect)

    # 마지막 구역: 지금 단 수. 앞 구역이 있으면 연속 구역.
    set_cols(final, cur)
    set_type(final, None if first else "continuous")
    sect_cols.append(cur)

    # 2단 구역 표: pandoc 은 쪽 폭 기준으로 열 격자를 잡으므로 단 폭(3969 twip)에 맞게 줄임
    idx = 0
    for el in list(body):
        if el.tag == qn("w:tbl") and sect_cols[min(idx, len(sect_cols) - 1)] == 2:
            grid = el.findall(qn("w:tblGrid") + "/" + qn("w:gridCol"))
            total = sum(int(g.get(qn("w:w"), "0")) for g in grid)
            if total > COL_WIDTH:
                for g in grid:
                    g.set(qn("w:w"), str(int(int(g.get(qn("w:w"))) * COL_WIDTH / total)))
        sp = el.find(qn("w:pPr") + "/" + qn("w:sectPr")) if el.tag == qn("w:p") else None
        if sp is not None:
            idx += 1

    # 1단 영역 요소(최상위)
    onecol = set()
    if onecol_anchor is not None:
        el = onecol_anchor.getnext()
        while el is not None:
            onecol.add(el)
            el = el.getnext()

    # 표: 가운데 정렬, 격자 테두리, 머리 행 회색·굵게, 칸 문단은 표 스타일(1단 구역은 8pt)
    tid = style_id(doc, "SoNA Table Text")
    tid1 = style_id(doc, "SoNA Table Text 1col") or tid
    for tbl in body.iter(qn("w:tbl")):
        tblpr = tbl.find(qn("w:tblPr"))
        if tblpr is not None:
            for jc in tblpr.findall(qn("w:jc")):
                tblpr.remove(jc)
            jc = OxmlElement("w:jc")
            jc.set(qn("w:val"), "center")
            # tblPr 순서: tblStyle, tblpPr, tblOverlap, bidiVisual, tblStyleRowBandSize, tblStyleColBandSize, tblW, jc,
            #             tblCellSpacing, tblInd, tblBorders, shd, tblLayout, tblCellMar, tblLook, tblCaption, ...
            w = tblpr.find(qn("w:tblW"))
            if w is not None:
                w.addnext(jc)
            else:
                tblpr.append(jc)
            for old in tblpr.findall(qn("w:tblBorders")):
                tblpr.remove(old)
            borders = OxmlElement("w:tblBorders")
            for side in ("top", "left", "bottom", "right", "insideH", "insideV"):
                b = OxmlElement("w:" + side)
                for k, v in (("val", "single"), ("sz", "4"), ("space", "0"), ("color", "000000")):
                    b.set(qn("w:" + k), v)
                borders.append(b)
            anchor = None
            for tag in ("w:tblInd", "w:tblCellSpacing", "w:jc"):
                anchor = tblpr.find(qn(tag))
                if anchor is not None:
                    break
            if anchor is not None:
                anchor.addnext(borders)
            else:
                tblpr.append(borders)
        # 머리 행(tblHeader): 칸 바탕 옅은 회색, 글자 굵게
        for tr in tbl.findall(qn("w:tr")):
            trpr = tr.find(qn("w:trPr"))
            if trpr is None or trpr.find(qn("w:tblHeader")) is None:
                continue
            for tc in tr.findall(qn("w:tc")):
                tcpr = tc.find(qn("w:tcPr"))
                if tcpr is None:
                    tcpr = OxmlElement("w:tcPr")
                    tc.insert(0, tcpr)
                for old in tcpr.findall(qn("w:shd")):
                    tcpr.remove(old)
                shd = OxmlElement("w:shd")
                shd.set(qn("w:val"), "clear")
                shd.set(qn("w:color"), "auto")
                shd.set(qn("w:fill"), "EBEBEB")
                # tcPr 순서: cnfStyle, tcW, gridSpan, hMerge, vMerge, tcBorders, shd, noWrap, tcMar, ...
                after = None
                for tag in ("w:tcBorders", "w:vMerge", "w:hMerge", "w:gridSpan", "w:tcW", "w:cnfStyle"):
                    after = tcpr.find(qn(tag))
                    if after is not None:
                        break
                if after is not None:
                    after.addnext(shd)
                else:
                    tcpr.insert(0, shd)
                for r in tc.iter(qn("w:r")):
                    rpr = r.find(qn("w:rPr"))
                    if rpr is None:
                        rpr = OxmlElement("w:rPr")
                        r.insert(0, rpr)
                    if rpr.find(qn("w:b")) is None:
                        b = OxmlElement("w:b")
                        rstyle = rpr.find(qn("w:rStyle"))
                        if rstyle is not None:
                            rstyle.addnext(b)
                        else:
                            rpr.insert(0, b)
        sid = tid1 if tbl in onecol else tid
        if sid:
            for p in tbl.iter(qn("w:p")):
                ppr = p.find(qn("w:pPr"))
                if ppr is None:
                    ppr = OxmlElement("w:pPr")
                    p.insert(0, ppr)
                ps = ppr.find(qn("w:pStyle"))
                if ps is None:
                    ps = OxmlElement("w:pStyle")
                    ppr.insert(0, ps)
                ps.set(qn("w:val"), sid)

    # 1단 구역 문단: 9pt·줄 간격 15.5pt·문단 뒤 3.5pt 스타일로 (최상위 문단만; 표 안은 위에서 처리)
    remap = {}
    for src_name in ("Body Text", "First Paragraph", "Compact", "Block Text", "Heading 1", "Heading 2", "Heading 3"):
        a, b = style_id(doc, src_name), style_id(doc, "SoNA " + src_name + " 1col")
        if a and b:
            remap[a] = b
    for el in onecol:
        if el.tag != qn("w:p"):
            continue
        ps = el.find(qn("w:pPr") + "/" + qn("w:pStyle"))
        if ps is not None and ps.get(qn("w:val")) in remap:
            ps.set(qn("w:val"), remap[ps.get(qn("w:val"))])

    # 목차: 참고문헌 머리를 개요 수준 1로(목차에 들어가게), 문서를 열 때 필드(목차) 갱신
    ref_id = style_id(doc, "SoNA Reference Heading")
    for p in body.iter(qn("w:p")):
        ps = p.find(qn("w:pPr") + "/" + qn("w:pStyle"))
        if ps is not None and ref_id and ps.get(qn("w:val")) == ref_id:
            ppr = p.find(qn("w:pPr"))
            if ppr.find(qn("w:outlineLvl")) is None:
                ol = OxmlElement("w:outlineLvl")
                ol.set(qn("w:val"), "0")
                after = [qn(t) for t in ("w:textAlignment", "w:textboxTightWrap", "w:divId", "w:cnfStyle",
                                         "w:rPr", "w:sectPr", "w:pPrChange")]
                nxt = next((c for c in ppr if c.tag in after), None)
                if nxt is not None:
                    nxt.addprevious(ol)
                else:
                    ppr.append(ol)
    settings = doc.settings.element
    if settings.find(qn("w:updateFields")) is None:
        uf = OxmlElement("w:updateFields")
        uf.set(qn("w:val"), "true")
        later = [qn(t) for t in ("w:hdrShapeDefaults", "w:footnotePr", "w:endnotePr", "w:compat", "w:docVars",
                                 "w:rsids", "w:attachedSchema", "w:themeFontLang", "w:clrSchemeMapping",
                                 "w:doNotIncludeSubdocsInStats", "w:doNotAutoCompressPictures", "w:forceUpgrade",
                                 "w:captions", "w:readModeInkLockDown", "w:smartTagType", "w:shapeDefaults",
                                 "w:doNotEmbedSmartTags", "w:decimalSymbol", "w:listSeparator")]
        nxt = next((c for c in settings if c.tag in later or c.tag.endswith("}mathPr")
                    or c.tag.endswith("}schemaLibrary")), None)
        if nxt is not None:
            nxt.addprevious(uf)
        else:
            settings.append(uf)

    # 문서 속성 제목
    title_id = style_id(doc, "SoNA Title")
    for p in body.iter(qn("w:p")):
        ps = p.find(qn("w:pPr") + "/" + qn("w:pStyle"))
        if ps is not None and ps.get(qn("w:val")) == title_id:
            doc.core_properties.title = para_text(p).strip()
            break

    doc.save(dst)


if __name__ == "__main__":
    if len(sys.argv) != 3:
        sys.exit(__doc__)
    main(sys.argv[1], sys.argv[2])
