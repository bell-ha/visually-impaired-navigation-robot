--[==[
sona.lua — SoNA 인수인계서 양식 필터 (pandoc 3.x, LaTeX/docx 공용)

CONVENTIONS.md 의 Markdown 규칙을 교수님 논문 양식(국내 학술지 2단)으로 바꾼다.
  * YAML title-ko/title-en/author/affiliation/date/abstract-ko/keywords-ko/
    abstract-en/keywords-en → 1단 제목 블록 (요  약 / 키워드 / Abstract / Key words)
  * 본문은 2단으로 시작, 빈 div `::: onecolumn` 에서 1단으로 전환(끝까지 1단)
      - LaTeX: multicols 시작/끝
      - docx : 표지 문단([[SONA-SECT:...]])만 넣고 postprocess_docx.py 가 구역(sectPr)으로 바꿈
  * 레벨 1 제목(# …)마다 새 쪽. 단 첫 장은 제목 블록 아래 같은 쪽에서 시작
      - LaTeX: 2단이면 multicols 닫고 \clearpage 후 다시 열기, 1단이면 \clearpage
      - docx : [[SONA-SECT:pagebreak]] 표지 → 다음 문단에 '앞에서 쪽 나누기'(pageBreakBefore)
  * 2단 영역의 그림·표에 {.wide} → 두 단 전체 폭(146 mm). 1단 영역에서는 무시(본문 폭)
      - LaTeX: 쪽 맨 위가 원칙. place=chapter|early|top|here 로 자리 지정(place_wide 참고)
      - docx : 앞뒤에 [[SONA-SECT:widestart]]/[[SONA-SECT:wideend]] 표지 → 1단 연속 구역
  * 표: 격자(가로·세로줄), 머리 행 굵게 + 회색. 캡션 끝 {widths="30,14,32,24"} 로 열 폭 비율
  * 1단 전환 뒤 \sonaonecolumn(LaTeX): 본문 9pt/15pt, 표 8pt 등 (template.tex)
  * 그림/표 캡션 "한글 | English" → 가운데 두 줄, 자동 번호·접두어 없음, 표 캡션은 표 위
  * "# 참 고 문 헌" 아래 "[n] ..." 항목 → 내어쓰기 참고문헌
  * 제목 번호는 원고에 직접 쓰므로 자동 번호 없음(LaTeX 템플릿 secnumdepth=-2)
]==]

local stringify = pandoc.utils.stringify
local IS_LATEX = FORMAT:match('latex') ~= nil
local IS_DOCX = FORMAT:match('docx') ~= nil

-- 판형 (mm): 188 - 21 - 21 = 146, 단 간격 6 → 단 폭 70
local TEXT_W_MM = 146.0
local COL_W_MM = (TEXT_W_MM - 6.0) / 2
local PT_PER_MM = 72.27 / 25.4
local TABCOLSEP_PT = 4.0 -- template.tex 의 \tabcolsep 과 맞출 것

------------------------------------------------------------------------
-- 공용 도우미
------------------------------------------------------------------------
local function raw(s)
  if IS_LATEX then return pandoc.RawBlock('latex', s) end
  return pandoc.RawBlock('openxml', s)
end

local function strip(s)
  return (s:gsub('^%s+', ''):gsub('%s+$', ''))
end

local function latex_inlines(inls)
  return strip(pandoc.write(pandoc.Pandoc({ pandoc.Plain(inls) }), 'latex'))
end

local function latex_blocks(blks)
  return strip(pandoc.write(pandoc.Pandoc(blks), 'latex'))
end

local function is_space(x)
  return x.t == 'Space' or x.t == 'SoftBreak' or x.t == 'LineBreak'
end

local function trim_inlines(inls)
  local out = pandoc.Inlines({})
  for _, x in ipairs(inls) do out:insert(x) end
  while #out > 0 and is_space(out[1]) do out:remove(1) end
  while #out > 0 and is_space(out[#out]) do out:remove(#out) end
  return out
end

-- "한글 설명 | English caption" → ko, en
local function split_caption(inls)
  local ko, en, seen = pandoc.Inlines({}), pandoc.Inlines({}), false
  for _, x in ipairs(inls) do
    if not seen and x.t == 'Str' and x.text == '|' then
      seen = true
    elseif seen then
      en:insert(x)
    else
      ko:insert(x)
    end
  end
  return trim_inlines(ko), trim_inlines(en)
end

local function caption_inlines(cap)
  local out = pandoc.Inlines({})
  if not cap or not cap.long then return out end
  for i, b in ipairs(cap.long) do
    if b.content then
      if i > 1 then out:insert(pandoc.Space()) end
      out:extend(b.content)
    end
  end
  return out
end

-- 메타 값 → Inlines
local function meta_inlines(v)
  if v == nil then return nil end
  local ty = pandoc.utils.type(v)
  if ty == 'Inlines' then return pandoc.Inlines(v) end
  if ty == 'Blocks' then
    local out = pandoc.Inlines({})
    for i, b in ipairs(v) do
      if b.content then
        if i > 1 then out:insert(pandoc.Space()) end
        out:extend(b.content)
      end
    end
    return out
  end
  if ty == 'string' or ty == 'boolean' or ty == 'number' then
    return pandoc.Inlines({ pandoc.Str(tostring(v)) })
  end
  return pandoc.Inlines({ pandoc.Str(stringify(v)) })
end

local function has(inls) return inls ~= nil and #inls > 0 end

------------------------------------------------------------------------
-- PDF 글리프 폴백: U+3000 미만 글자가 휴먼명조·Times 둘 다에 있으면 그대로 두고,
-- 아니면 그 글자를 가진 서체로 감싼다(휴먼명조 → Times → Apple SD Gothic Neo → Apple Symbols).
-- 예: ①~⑥ ※ (휴먼명조만) / – — • − ≈ é (Times) / ✓ ☐ (Apple Symbols).
-- 범위표 glyphs.lua 는 make_glyphs.py 로 만든다(서체를 바꾸면 다시 실행).
------------------------------------------------------------------------
local GLYPHS = dofile(pandoc.path.join({ pandoc.path.directory(PANDOC_SCRIPT_FILE), 'glyphs.lua' }))
local FALLBACK = {
  { 'mincho', '\\sonamincho' },
  { 'times', '\\sonatimes' },
  { 'gothic', '\\sonagothic' },
  { 'symbols', '\\sonasymbols' },
}

local function has_glyph(key, cp)
  local rs = GLYPHS[key]
  local lo, hi = 1, #rs
  while lo <= hi do
    local mid = (lo + hi) // 2
    local r = rs[mid]
    if cp < r[1] then hi = mid - 1 elseif cp > r[2] then lo = mid + 1 else return true end
  end
  return false
end

-- 감쌀 서체 명령(없으면 nil = 그대로)
local function glyph_font(cp)
  if cp < 0x80 or cp >= 0x3000 then return nil end
  if has_glyph('mincho', cp) and has_glyph('times', cp) then return nil end
  for _, f in ipairs(FALLBACK) do
    if has_glyph(f[1], cp) then return f[2] end
  end
  return nil
end

local function fix_glyphs_str(el)
  local text = el.text
  local need = false
  for _, cp in utf8.codes(text) do if glyph_font(cp) then need = true; break end end
  if not need then return nil end
  local out, buf = pandoc.Inlines({}), {}
  local function flush()
    if #buf > 0 then out:insert(pandoc.Str(table.concat(buf))); buf = {} end
  end
  for _, cp in utf8.codes(text) do
    local cmd = glyph_font(cp)
    if cmd then
      flush()
      out:insert(pandoc.RawInline('latex', '{' .. cmd .. ' ' .. utf8.char(cp) .. '}'))
    else
      table.insert(buf, utf8.char(cp))
    end
  end
  flush()
  return out
end

local GLYPH_FILTER = { Str = fix_glyphs_str }

------------------------------------------------------------------------
-- 제목 블록
------------------------------------------------------------------------
local function titleblock_latex(m)
  local function L(x) return has(x) and latex_inlines(x) or '' end
  local affil = pandoc.Inlines({})
  if has(m.affiliation) then affil:extend(m.affiliation) end
  if has(m.date) then
    if #affil > 0 then affil:insert(pandoc.Str(',')); affil:insert(pandoc.Space()) end
    affil:extend(m.date)
  end
  if has(m.repository) then  -- 저장소 주소: 소속·날짜 다음 줄
    if #affil > 0 then affil:insert(pandoc.LineBreak()) end
    affil:extend(m.repository)
  end
  return raw(string.format(
    '\\sonatitleblock\n  {%s}\n  {%s}\n  {%s}\n  {%s}\n  {%s}\n  {%s}\n  {%s}\n  {%s}',
    L(m.title_ko), L(m.title_en), L(m.author), L(affil),
    L(m.abstract_ko), L(m.keywords_ko), L(m.abstract_en), L(m.keywords_en)))
end

local function styled(style, inls)
  return pandoc.Div({ pandoc.Para(inls) }, pandoc.Attr('', {}, { ['custom-style'] = style }))
end

local function cspan(style, inls)
  return pandoc.Span(inls, pandoc.Attr('', {}, { ['custom-style'] = style }))
end

local function titleblock_docx(m)
  local out = pandoc.Blocks({})
  if has(m.title_ko) or has(m.title_en) then
    local t = pandoc.Inlines({})
    if has(m.title_ko) then t:extend(m.title_ko) end
    if has(m.title_en) then
      if #t > 0 then t:insert(pandoc.LineBreak()) end
      t:insert(pandoc.Str('('))
      t:extend(m.title_en)
      t:insert(pandoc.Str(')'))
    end
    out:insert(styled('SoNA Title', t))
  end
  if has(m.author) or has(m.affiliation) or has(m.date) or has(m.repository) then
    local a = pandoc.Inlines({})
    if has(m.author) then a:extend(m.author) end
    local sub = pandoc.Inlines({})
    if has(m.affiliation) then sub:extend(m.affiliation) end
    if has(m.date) then
      if #sub > 0 then sub:insert(pandoc.Str(',')); sub:insert(pandoc.Space()) end
      sub:extend(m.date)
    end
    if has(m.repository) then
      if #sub > 0 then sub:insert(pandoc.LineBreak()) end
      sub:extend(m.repository)
    end
    if #sub > 0 then
      if #a > 0 then a:insert(pandoc.LineBreak()) end
      a:insert(cspan('SoNA Affiliation', sub))
    end
    out:insert(styled('SoNA Author', a))
  end
  if has(m.abstract_ko) then
    local p = pandoc.Inlines({ cspan('SoNA Abstract Head', { pandoc.Str('요  약') }), pandoc.Space() })
    p:extend(m.abstract_ko)
    out:insert(styled('SoNA Abstract KO', p))
  end
  if has(m.keywords_ko) then
    local p = pandoc.Inlines({ pandoc.Strong({ pandoc.Str('키워드 :') }), pandoc.Space() })
    p:extend(m.keywords_ko)
    out:insert(styled('SoNA Keywords KO', p))
  end
  if has(m.abstract_en) then
    local p = pandoc.Inlines({ cspan('SoNA Abstract Label', { pandoc.Str('Abstract') }), pandoc.Space() })
    p:extend(m.abstract_en)
    out:insert(styled('SoNA Abstract EN', p))
  end
  if has(m.keywords_en) then
    local p = pandoc.Inlines({ pandoc.Strong({ pandoc.Str('Key words :') }), pandoc.Space() })
    p:extend(m.keywords_en)
    out:insert(styled('SoNA Keywords EN', p))
  end
  return out
end

local function docx_marker(kind)
  return raw('<w:p><w:r><w:t>[[SONA-SECT:' .. kind .. ']]</w:t></w:r></w:p>')
end

------------------------------------------------------------------------
-- 그림
------------------------------------------------------------------------
local function first_image(blocks)
  local img
  pandoc.Blocks(blocks):walk({ Image = function(i) if not img then img = i end end })
  return img
end

local function latex_width(w)
  if not w or w == '' then return nil end
  local p = w:match('^%s*([%d%.]+)%%%s*$')
  if p then return string.format('%.3f\\linewidth', tonumber(p) / 100) end
  local px = w:match('^%s*([%d%.]+)px%s*$')
  if px then return string.format('%.2fin', tonumber(px) / 96) end
  return w
end

local function latex_caption(ko, en)
  return string.format('\\sonacaption{%s}{%s}', latex_inlines(ko), latex_inlines(en))
end

-- {.wide} 그림·표인가 (그림 속성은 Image 또는 Figure 에, 표 속성은 캡션 끝 {.wide} 로)
local function is_wide(b)
  if b.t == 'Table' then return b.classes ~= nil and b.classes:includes('wide') end
  if b.t ~= 'Figure' then return false end
  if b.classes and b.classes:includes('wide') then return true end
  local img = first_image(b.content)
  return img ~= nil and img.classes:includes('wide')
end

-- 넓은 그림·표의 자리 지정 place=chapter|early|top|here (없으면 nil)
local function wide_place(b)
  local p = b.attributes and b.attributes.place
  if not p and b.t == 'Figure' then
    local img = first_image(b.content)
    p = img and img.attributes.place
  end
  return p
end

-- 캡션 앞머리("그림 9", "표 9") — 빌드 로그 표시용
local function block_label(b)
  local ko = split_caption(caption_inlines(b.caption))
  local words = {}
  for _, x in ipairs(ko) do
    if x.t == 'Str' then table.insert(words, x.text) end
    if #words >= 2 then break end
  end
  return (table.concat(words, ' '):gsub('[\\{}%%#%$&%^_~]', ''))
end

-- region: 'two'(단 폭, 그 자리) / 'one'(본문 폭, float) / 'wide'(2단 사이 본문 폭, 그 자리)
local function figure_latex(fig, region, mark)
  -- 'widefloat': 두 단 폭 그림을 쪽 맨 위에 띄운다(figure*). 크기 계산은 'wide' 와 같다.
  local as_float = region == 'widefloat'
  if as_float then region = 'wide' end
  local img = first_image(fig.content)
  if not img then return nil end
  local ko, en = split_caption(caption_inlines(fig.caption))
  local w = latex_width(img.attributes.width)
  local maxh = region == 'two' and '0.40\\textheight' or (region == 'wide' and '0.50\\textheight' or '0.60\\textheight')
  local inc
  if w then
    inc = string.format('\\includegraphics[width=%s,height=%s,keepaspectratio]{%s}', w, maxh, img.src)
  elseif region == 'two' or region == 'wide' then
    inc = string.format('\\includegraphics[width=\\linewidth,height=%s,keepaspectratio]{%s}', maxh, img.src)
  else
    inc = string.format('\\pandocbounded{\\includegraphics[keepaspectratio]{%s}}', img.src)
  end
  local cap = '\\par\\vspace{4pt}\n' .. latex_caption(ko, en)
  if as_float then
    return raw('\\begin{figure*}[t]\n\\centering\n' .. (mark or '') .. inc .. '\n' .. cap .. '\n\\end{figure*}')
  end
  if region == 'two' or region == 'wide' then
    -- multicols 안에서는 float 를 못 쓰므로 그 자리에 고정(그림+캡션은 한 덩어리).
    -- wide 는 multicols 밖(전체 폭)이지만 글 순서를 지키려고 역시 그 자리에.
    return raw('\\begin{sonafigure}\n' .. inc .. '\n' .. cap .. '\n\\end{sonafigure}')
  end
  return raw('\\begin{figure}[!htbp]\n\\centering\n' .. inc .. '\n' .. cap .. '\n\\end{figure}')
end

local function figure_docx(fig, region)
  local ko, en = split_caption(caption_inlines(fig.caption))
  local cap = pandoc.Inlines({})
  cap:extend(ko)
  if #en > 0 then cap:insert(pandoc.LineBreak()); cap:extend(en) end
  fig.caption = pandoc.Caption(pandoc.Blocks({ pandoc.Plain(cap) }))
  -- 2단 영역: % 너비를 단 폭(70 mm) 기준 절대 길이로 바꿈 (pandoc 은 쪽 폭 기준으로 계산하므로)
  fig.content = fig.content:walk({
    Image = function(img)
      local w = img.attributes.width
      local base = region == 'two' and COL_W_MM or TEXT_W_MM -- 'one'·'wide' 는 본문 폭
      local p = w and w:match('^%s*([%d%.]+)%%%s*$')
      if p then
        img.attributes.width = string.format('%.1fmm', base * tonumber(p) / 100)
        img.attributes.height = nil
      elseif not w and region == 'two' then
        img.attributes.width = string.format('%.1fmm', base)
        img.attributes.height = nil
      end
      return img
    end,
  })
  return fig
end

------------------------------------------------------------------------
-- 표 (격자: 가로줄·세로줄 모두, 머리 행 굵게 + 옅은 회색)
------------------------------------------------------------------------
local ALIGN = { AlignLeft = 'l', AlignRight = 'r', AlignCenter = 'c', AlignDefault = 'l' }
local RAGGED = { l = '\\raggedright', r = '\\raggedleft', c = '\\centering' }

-- 표 글자 크기(pt): 2단 영역·두 단 폭 표 7.5, 1단 영역 8 (template.tex 의 \sonatablefont 과 맞출 것)
local function table_font_pt(region)
  return region == 'one' and 8.0 or 7.5
end

-- 대략 폭(em): 한글 1, 공백 0.5, 그 밖 0.55
local function vislen(s)
  local n = 0
  for _, c in utf8.codes(s) do
    if c >= 0x1100 then n = n + 1.0 elseif c == 32 then n = n + 0.5 else n = n + 0.55 end
  end
  return n
end

-- 코드(경로·토픽 이름)는 / , 뒤에서 줄을 바꿀 수 있게 한다(그래도 길면 _ = 뒤). PDF 만 해당(\allowbreak).
-- 끊을 수 없는 조각(가장 긴 낱말 폭 계산용)
local function code_pieces(text)
  local out = {}
  for piece in (text .. ' '):gmatch('([^/,_=%s]*[/,_=%s]?)') do
    if piece ~= '' then table.insert(out, piece) end
  end
  return out
end

-- 칸 안에서 끊을 수 없는 낱말들
local function cell_words(c)
  local words = {}
  pandoc.Blocks(c.contents):walk({
    Str = function(s) table.insert(words, s.text) end,
    Code = function(k) for _, p in ipairs(code_pieces(k.text)) do table.insert(words, p) end end,
  })
  return words
end

-- 칸 안의 Code 를 줄바꿈 가능한 형태로 (LaTeX)
local TEX_ESC = {
  ['\\'] = '\\textbackslash{}', ['{'] = '\\{', ['}'] = '\\}', ['$'] = '\\$', ['&'] = '\\&',
  ['#'] = '\\#', ['^'] = '\\textasciicircum{}', ['_'] = '\\_', ['%'] = '\\%', ['~'] = '\\textasciitilde{}',
}
local function code_breakable_latex(text)
  local out, prev = {}, ' '
  for _, cp in utf8.codes(text) do
    local ch = utf8.char(cp)
    table.insert(out, TEX_ESC[ch] or ch)
    -- 이름 맨 앞의 / 뒤에서는 끊지 않는다("/" 만 줄 끝에 남지 않게)
    if (ch == '/' and prev ~= ' ' and prev ~= ',') or ch == ',' then table.insert(out, '\\allowbreak{}')
    elseif ch == '_' or ch == '=' then table.insert(out, '\\penalty300{}') end -- 그래도 길면 _ = 뒤에서
    prev = ch
  end
  return pandoc.RawInline('latex', '\\sonatablecode{' .. table.concat(out) .. '}')
end

local function cell_code_filter()
  if IS_LATEX then
    return { Code = function(k) return code_breakable_latex(k.text) end }
  end
  -- docx: 그대로 둔다. Word 는 칸보다 긴 낱말을 칸 끝에서 끊는다.
  -- (폭 없는 공백을 넣으면 복사한 토픽 이름·경로에 보이지 않는 글자가 섞인다)
  return {}
end

local function collect_rows(tbl)
  local head, body = {}, {}
  for _, r in ipairs(tbl.head.rows) do table.insert(head, r) end
  for _, b in ipairs(tbl.bodies) do
    for _, r in ipairs(b.head) do table.insert(body, { row = r, head = true }) end
    for _, r in ipairs(b.body) do table.insert(body, { row = r, head = false }) end
  end
  for _, r in ipairs(tbl.foot.rows) do table.insert(body, { row = r, head = false }) end
  return head, body
end

local RULE_PT = 0.4 -- template.tex 의 \arrayrulewidth 과 맞출 것

local function avail_pt(region)
  return ((region == 'two') and COL_W_MM or TEXT_W_MM) * PT_PER_MM
end

-- 원고가 준 열 폭 비율: Table: 캡션 {widths="30,12,30,28"}
local function given_widths(tbl)
  local w = tbl.attributes and tbl.attributes.widths
  if not w then return nil end
  local out, sum = {}, 0
  for v in w:gmatch('[%d%.]+') do table.insert(out, tonumber(v)); sum = sum + tonumber(v) end
  if #out ~= #tbl.colspecs or sum <= 0 then
    io.stderr:write('sona.lua: widths 개수가 열 수와 다릅니다: ' .. w .. '\n')
    return nil
  end
  for i = 1, #out do out[i] = out[i] / sum end
  return out
end

-- 열 폭 결정. 원고에 widths 가 있으면 그 비율, 없으면 내용 길이로 자동 계산
-- (pipe table 의 대시 개수는 무시 — PDF·docx 가 같은 폭이 되게).
-- 자연 폭으로 들어가면 nil, 아니면 \linewidth 대비 비율 목록(칸 여백·세로줄 제외한 글 폭).
local function column_fracs(tbl, head, body, region)
  local n = #tbl.colspecs
  local font = table_font_pt(region)
  local avail = avail_pt(region)
  local content = avail - n * 2 * TABCOLSEP_PT - (n + 1) * RULE_PT - 1
  local gw = given_widths(tbl)
  if gw then
    local fr = {}
    for i = 1, n do fr[i] = gw[i] * content / avail end
    return fr
  end
  local widths = {}
  do
    local need, minw = {}, {}
    for i = 1, n do need[i] = 1.5 * font; minw[i] = 0 end
    local function scan(row)
      local ci = 1
      for _, c in ipairs(row.cells) do
        if c.col_span == 1 and ci <= n then
          local L = vislen(stringify(c.contents)) * font * 1.08 + 4
          if L > need[ci] then need[ci] = L end
          for _, word in ipairs(cell_words(c)) do
            local W = vislen(word) * font * 1.08 + 4
            if W > minw[ci] then minw[ci] = W end
          end
        end
        ci = ci + c.col_span
      end
    end
    for _, r in ipairs(head) do scan(r) end
    for _, e in ipairs(body) do scan(e.row) end
    local total = 0
    for i = 1, n do total = total + need[i] end
    if total <= content then return nil end -- 자연 폭으로 충분
    -- 짧은 열은 자연 폭, 남는 폭은 긴 열에 비례 배분
    local fixed, budget = {}, content
    local changed = true
    while changed do
      changed = false
      local free, freesum = 0, 0
      for i = 1, n do if not fixed[i] then free = free + 1; freesum = freesum + need[i] end end
      if free == 0 then break end
      local fair = budget / free
      for i = 1, n do
        if not fixed[i] and need[i] <= fair then
          fixed[i] = true; widths[i] = need[i]; budget = budget - need[i]; changed = true
        end
      end
      if not changed then
        for i = 1, n do if not fixed[i] then widths[i] = budget * need[i] / freesum end end
      end
    end
    -- 끊을 수 없는 가장 긴 낱말보다 좁은 열은 넓히고, 그만큼 다른 열에서 비례해 뺌
    local short, spare = 0, 0
    for i = 1, n do
      if widths[i] < minw[i] then short = short + (minw[i] - widths[i]); widths[i] = minw[i]
      else spare = spare + (widths[i] - minw[i]) end
    end
    if short > 0 and spare > 0 then
      local k = math.min(1, short / spare)
      for i = 1, n do
        if widths[i] > minw[i] then widths[i] = widths[i] - (widths[i] - minw[i]) * k end
      end
    end
  end
  local fr = {}
  for i = 1, n do fr[i] = widths[i] / avail end
  return fr
end

local function cell_latex(c)
  local s = latex_blocks(pandoc.Blocks(c.contents):walk(cell_code_filter()))
  s = s:gsub('\n%s*\n', ' '):gsub('\n', ' ')
  return s
end

local function row_latex(row, aligns, bold)
  local parts = {}
  local ci = 1
  for _, c in ipairs(row.cells) do
    local s = cell_latex(c)
    if bold and s ~= '' then s = '{\\bfseries ' .. s .. '}' end
    if c.col_span > 1 then
      s = string.format('\\multicolumn{%d}{%sc|}{%s}', c.col_span, ci == 1 and '|' or '', s)
    end
    table.insert(parts, s)
    ci = ci + c.col_span
  end
  return (bold and '\\rowcolor{sonahead}' or '') .. table.concat(parts, ' & ') .. ' \\\\ \\hline'
end

-- region: 'two'(단 폭, 그 자리) / 'one'(1단 영역, longtable)
--         'wide'(2단 영역의 두 단 폭, 그 자리) / 'widefloat'(두 단 폭, 쪽 맨 위 table*)
local function table_latex(tbl, region, mark)
  local as_float = region == 'widefloat'
  if as_float then region = 'wide' end
  local head, body = collect_rows(tbl)
  local aligns, spec = {}, {}
  local fr = column_fracs(tbl, head, body, region)
  for i, cs in ipairs(tbl.colspecs) do
    aligns[i] = ALIGN[cs[1]] or 'l'
    if fr then
      spec[i] = string.format('>{%s\\arraybackslash}p{%.4f\\linewidth}', RAGGED[aligns[i]], fr[i])
    else
      spec[i] = aligns[i]
    end
  end
  local colspec = '|' .. table.concat(spec, '|') .. '|'
  local headtex = {}
  for _, r in ipairs(head) do table.insert(headtex, row_latex(r, aligns, true)) end
  local bodytex = {}
  for _, e in ipairs(body) do table.insert(bodytex, row_latex(e.row, aligns, e.head)) end
  local ko, en = split_caption(caption_inlines(tbl.caption))
  local cap = (#ko > 0 or #en > 0)
      and string.format('\\sonatablecaption{%s}{%s}', latex_inlines(ko), latex_inlines(en)) or ''
  local H = table.concat(headtex, '\n')
  local B = table.concat(bodytex, '\n')
  local t = {}
  -- 1단 영역의 짧은 표(본문 6행 이하)는 쪽에서 나누지 않는다: 캡션과 첫 행만 쪽 끝에 남는 일을 막는다
  local short_one = (region ~= 'two' and region ~= 'wide') and #body <= 6
  if region == 'two' or region == 'wide' or short_one then
    if as_float then
      table.insert(t, '\\begin{table*}[t]\n\\centering')
      if mark then table.insert(t, mark) end
    else
      table.insert(t, '\\begin{sonatable}')
    end
    if cap ~= '' then table.insert(t, cap) end
    table.insert(t, '\\sonatablefont')
    table.insert(t, '\\begin{tabular}{' .. colspec .. '}')
    table.insert(t, '\\hline')
    if #headtex > 0 then table.insert(t, H) end
    table.insert(t, B)
    table.insert(t, '\\end{tabular}')
    table.insert(t, as_float and '\\end{table*}' or '\\end{sonatable}')
  else
    -- 캡션은 longtable 첫 머리 안에 둔다: 캡션만 쪽 끝에 남지 않고, 밖에 두고 \\needspace 로
    -- 쪽을 넘기면 longtable 출력 루틴이 머리 행을 캡션 위에 한 번 더 찍는 문제가 있었다.
    table.insert(t, '\\begin{sonalongtable}')
    table.insert(t, '\\begin{longtable}{' .. colspec .. '}')
    if cap ~= '' then
      table.insert(t, string.format('\\multicolumn{%d}{@{}c@{}}{\\begin{minipage}{\\linewidth}%s\\end{minipage}} \\\\', #tbl.colspecs, cap))
    end
    table.insert(t, '\\hline')
    if #headtex > 0 then
      table.insert(t, H)
      table.insert(t, '\\endfirsthead')
      table.insert(t, '\\hline'); table.insert(t, H)
      table.insert(t, '\\endhead')
    else
      table.insert(t, '\\endfirsthead'); table.insert(t, '\\hline'); table.insert(t, '\\endhead')
    end
    table.insert(t, B)
    table.insert(t, '\\end{longtable}')
    table.insert(t, '\\end{sonalongtable}')
  end
  return raw(table.concat(t, '\n'))
end

local function table_docx(tbl, region)
  if region == 'widefloat' then region = 'wide' end
  -- 1단 영역·두 단 폭 표: PDF 와 같은 열 폭 비율을 docx 에도 줌 (2단 영역은 Word 자동 맞춤)
  if region == 'one' or region == 'wide' or given_widths(tbl) then
    local head, body = collect_rows(tbl)
    local fr = column_fracs(tbl, head, body, region)
    if fr then
      local n = #tbl.colspecs
      local avail = avail_pt(region)
      local extra = (n * 2 * TABCOLSEP_PT + (n + 1) * RULE_PT) / avail / n
      local scale = (region == 'two') and (COL_W_MM / TEXT_W_MM) or 1
      local specs = {}
      for i, cs in ipairs(tbl.colspecs) do specs[i] = { cs[1], (fr[i] + extra) * scale } end
      tbl.colspecs = specs
    end
  end
  -- 칸 안 코드: / 뒤 줄바꿈 허용
  local f = cell_code_filter()
  local function fix_row(r)
    for _, c in ipairs(r.cells) do c.contents = pandoc.Blocks(c.contents):walk(f) end
  end
  for _, r in ipairs(tbl.head.rows) do fix_row(r) end
  for _, b in ipairs(tbl.bodies) do
    for _, r in ipairs(b.head) do fix_row(r) end
    for _, r in ipairs(b.body) do fix_row(r) end
  end
  local ko, en = split_caption(caption_inlines(tbl.caption))
  local cap = pandoc.Inlines({})
  cap:extend(ko)
  if #en > 0 then cap:insert(pandoc.LineBreak()); cap:extend(en) end
  tbl.caption = pandoc.Caption(pandoc.Blocks(#cap > 0 and { pandoc.Plain(cap) } or {}))
  return tbl
end

------------------------------------------------------------------------
-- 코드 블록 (LaTeX: fvextra 로 줄바꿈 허용)
------------------------------------------------------------------------
local function code_latex(cb)
  local text = cb.text:gsub('\\end{sonacode}', '\\end {sonacode}')
  -- 짧은 코드 블록(15줄 이하)은 쪽에서 나누지 않는다(테두리가 쪽을 넘어 갈리지 않게)
  local _, nl = cb.text:gsub('\n', '')
  local opt = (nl + 1 <= 15) and '[samepage=true]' or ''
  return raw('\\begin{sonacode}' .. opt .. '\n' .. text .. '\n\\end{sonacode}')
end

------------------------------------------------------------------------
-- 참고문헌
------------------------------------------------------------------------
local function is_ref_heading(b)
  if b.t ~= 'Header' then return false end
  local s = stringify(b.content):gsub('%s', '')
  return s == '참고문헌' or s:lower() == 'references'
end

local function ref_heading(b)
  local text = stringify(b.content)
  if IS_LATEX then
    -- 목차에 '참고문헌' 항목을 넣는다(\section 이 아니라 직접 조판하는 머리라 자동으로 안 들어감)
    return raw('\\phantomsection\\addcontentsline{toc}{section}{참고문헌}\n'
      .. '\\sonarefheading{' .. latex_inlines(b.content) .. '}')
  end
  return styled('SoNA Reference Heading', { pandoc.Str(text) })
end

-- Para/Plain 한 개 안에 줄바꿈으로 이어진 "[n] ..." 여러 개를 항목별로 나눔
local function split_refs(inls)
  local entries, cur = {}, nil
  local i = 1
  while i <= #inls do
    local x = inls[i]
    local starts = x.t == 'Str' and x.text:match('^%[%d+%]$')
    local at_line_start = (i == 1) or (inls[i - 1].t == 'SoftBreak' or inls[i - 1].t == 'LineBreak')
    if starts and at_line_start then
      if cur then table.insert(entries, cur) end
      cur = { label = x.text, body = pandoc.Inlines({}) }
    elseif cur then
      cur.body:insert(x)
    else
      cur = { label = nil, body = pandoc.Inlines({ x }) }
    end
    i = i + 1
  end
  if cur then table.insert(entries, cur) end
  for _, e in ipairs(entries) do e.body = trim_inlines(e.body) end
  return entries
end

local function ref_entries(b)
  local entries = {}
  if b.t == 'OrderedList' then
    local start = b.listAttributes and b.listAttributes.start or b.start or 1
    for k, item in ipairs(b.content) do
      local inls = pandoc.Inlines({})
      for j, blk in ipairs(item) do
        if blk.content then
          if j > 1 then inls:insert(pandoc.Space()) end
          inls:extend(blk.content)
        end
      end
      table.insert(entries, { label = '[' .. (start + k - 1) .. ']', body = trim_inlines(inls) })
    end
  else
    entries = split_refs(b.content)
  end
  return entries
end

local function ref_entry_block(e)
  if IS_LATEX then
    local lab = e.label and ('[{' .. e.label .. '}]') or '[]'
    return raw('\\item' .. lab .. ' ' .. latex_inlines(e.body))
  end
  local inls = pandoc.Inlines({})
  if e.label then inls:insert(pandoc.Str(e.label)); inls:insert(pandoc.Str('\t')) end
  inls:extend(e.body)
  return styled('SoNA Reference', inls)
end

------------------------------------------------------------------------
-- 문서 전체
------------------------------------------------------------------------
local function process(block, region, mark)
  local f = {}
  if IS_LATEX then
    f.Figure = function(fig) return figure_latex(fig, region, mark) end
    f.Table = function(t) return table_latex(t, region, mark) end
    f.CodeBlock = code_latex
  elseif IS_DOCX then
    f.Figure = function(fig) return figure_docx(fig, region) end
    f.Table = function(t) return table_docx(t, region) end
  end
  local out = pandoc.Blocks({ block }):walk(f)
  if IS_LATEX then
    -- 본문 인라인 코드도 표 칸과 같은 줄바꿈 자리(/ 뒤, _ = 뒤)를 준다(긴 경로가 줄을 벌리지 않게).
    -- 표·그림을 먼저 처리한 뒤에 돌린다(표 열 폭 계산이 칸 안 Code 를 그대로 보게)
    out = out:walk({ Code = function(k) return code_breakable_latex(k.text) end })
  end
  return out
end

local chapter_names = {}

function Pandoc(doc)
  local meta = doc.meta
  -- 장 이름(글리프 폴백 전 원문): 빌드 로그의 장별 시작 쪽 표시용
  chapter_names = {}
  local function collect(blocks)
    for _, b in ipairs(blocks) do
      if b.t == 'Header' and b.level == 1 then table.insert(chapter_names, stringify(b.content))
      elseif b.t == 'Div' and b.classes:includes('onecolumn') then collect(b.content) end
    end
  end
  collect(doc.blocks)
  if IS_LATEX then
    doc.blocks = doc.blocks:walk(GLYPH_FILTER)
    for _, k in ipairs({ 'title-ko', 'title-en', 'author', 'affiliation', 'date',
                         'abstract-ko', 'keywords-ko', 'abstract-en', 'keywords-en' }) do
      local ty = meta[k] ~= nil and pandoc.utils.type(meta[k])
      if ty == 'Inlines' or ty == 'Blocks' then
        meta[k] = meta[k]:walk(GLYPH_FILTER)
      end
    end
  end
  local m = {
    title_ko = meta_inlines(meta['title-ko']),
    title_en = meta_inlines(meta['title-en']),
    author = meta_inlines(meta['author']),
    affiliation = meta_inlines(meta['affiliation']),
    date = meta_inlines(meta['date']),
    repository = meta_inlines(meta['repository']),
    abstract_ko = meta_inlines(meta['abstract-ko']),
    keywords_ko = meta_inlines(meta['keywords-ko']),
    abstract_en = meta_inlines(meta['abstract-en']),
    keywords_en = meta_inlines(meta['keywords-en']),
  }

  local out = pandoc.Blocks({})
  -- 2단 구간: 장이 끝나는 구간은 좌우 균형을 맞추지 않고 왼쪽 단부터 채운다(multicols*).
  -- 넓은 그림 앞에서 끊기는 구간은 균형을 맞춘다(그림 위 빈 칸 방지).
  local last_begin_idx = nil -- 지금 2단 구간의 시작 블록 위치
  local early_pos = nil      -- 'early' 넓은 그림·표를 넣을 자리(이 장 첫 2단 구간의 맨 앞)
  -- out[pos] 앞에 blocks 를 끼우고, 뒤로 밀린 위치 기록을 고친다
  local function insert_at(pos, blocks)
    for k = #blocks, 1, -1 do table.insert(out, pos, blocks[k]) end
    local n = #blocks
    if last_begin_idx and last_begin_idx >= pos then last_begin_idx = last_begin_idx + n end
    if early_pos and early_pos >= pos then early_pos = early_pos + n end
  end
  local function begin_two()
    out:insert(raw('\\sonabegintwocol'))
    last_begin_idx = #out
  end
  local function end_two(unbalanced)
    if last_begin_idx and last_begin_idx == #out then
      -- 빈 2단 구간(넓은 그림이 구간 끝에 놓인 경우): 시작 표지만 지운다
      out:remove(#out)
      if early_pos and early_pos > #out then early_pos = nil end
    elseif unbalanced and last_begin_idx then
      out[last_begin_idx] = raw('\\sonabegintwocolU')
      out:insert(raw('\\sonaendtwocolU'))
    else
      out:insert(raw('\\sonaendtwocol'))
    end
    last_begin_idx = nil
  end
  if IS_LATEX then
    out:insert(titleblock_latex(m))
    out:insert(raw('\\sonatoc'))   -- 목차(2단) 뒤 새 쪽에서 1장
    begin_two()
    early_pos = #out + 1
  elseif IS_DOCX then
    out:extend(titleblock_docx(m))
    -- 목차: Word 자동 목차 필드(장·절). 문서를 열 때 갱신하도록 postprocess_docx.py 가 updateFields 를 켠다
    out:insert(raw('<w:p><w:pPr><w:keepNext/><w:spacing w:before="240" w:after="120"/><w:jc w:val="center"/></w:pPr>'
      .. '<w:r><w:rPr><w:sz w:val="18"/></w:rPr><w:t xml:space="preserve">목  차</w:t></w:r></w:p>'))
    out:insert(raw('<w:p><w:r><w:fldChar w:fldCharType="begin" w:dirty="true"/></w:r>'
      .. '<w:r><w:instrText xml:space="preserve"> TOC \\o "1-2" \\h \\z \\u \\t "SoNA Heading 1 1col,1,SoNA Heading 2 1col,2" </w:instrText></w:r>'
      .. '<w:r><w:fldChar w:fldCharType="separate"/></w:r>'
      .. '<w:r><w:t>목차가 비어 있으면 여기를 오른쪽 클릭해 [필드 업데이트]를 누른다.</w:t></w:r>'
      .. '<w:r><w:fldChar w:fldCharType="end"/></w:r></w:p>'))
    out:insert(docx_marker('title'))
    out:insert(docx_marker('pagebreak'))  -- 1장은 목차 다음 쪽에서
  end

  local region = 'two'
  local refs = nil -- 모으는 중인 참고문헌 항목
  local in_refs = false

  local function flush_refs()
    if refs and #refs > 0 then
      if IS_LATEX then out:insert(raw('\\begin{sonarefs}')) end
      for _, e in ipairs(refs) do out:insert(ref_entry_block(e)) end
      if IS_LATEX then out:insert(raw('\\end{sonarefs}')) end
    end
    refs = nil
  end

  local chapter_no = 0
  -- 장 글의 끝: 끝난 쪽을 로그에 남기고(넓은 그림만 있는 쪽 점검용) 2단이면 구간을 닫는다
  local function end_chapter_text()
    if not IS_LATEX then return end
    local mk = raw('\\sonaendmark{' .. chapter_no .. '}')
    if region == 'two' and last_begin_idx then
      if last_begin_idx == #out then
        out:remove(#out); last_begin_idx = nil
        out:insert(mk)
      else
        out:insert(mk)
        end_two(true)
      end
    else
      out:insert(mk)
    end
  end

  local function to_one_column()
    if region ~= 'two' then return end
    flush_refs()
    if IS_LATEX then
      end_chapter_text()
      out:insert(raw('\\sonaonecolumn')) -- 1단 영역: 본문 9pt, 줄 간격 15.5pt, 문단 사이 3.5pt
    elseif IS_DOCX then
      out:insert(docx_marker('onecolumn'))
    end
    region = 'one'
  end

  -- 레벨 1 제목 앞 새 쪽 (첫 장은 제외: 제목 블록 아래 같은 쪽)
  local seen_chapter = false
  local chapter_top_idx = nil   -- 장 첫 쪽 맨 위(\clearpage 바로 뒤) 위치
  local wide_in_chapter = 0
  local function chapter_break(b)
    if b.t ~= 'Header' or b.level ~= 1 then return end
    if seen_chapter then
      if IS_LATEX then
        if region == 'two' then
          end_chapter_text()
          out:insert(raw('\\clearpage'))
          chapter_top_idx = #out   -- 이 장 첫 넓은 그림을 넣을 자리(쪽 맨 위, 2단 시작 전)
          begin_two()
          early_pos = #out + 1
        else
          out:insert(raw('\\clearpage'))
        end
      elseif IS_DOCX then
        out:insert(docx_marker('pagebreak'))
      end
    end
    wide_in_chapter = 0
    chapter_no = chapter_no + 1
    seen_chapter = true
    -- 빌드 확인용: 장 시작 쪽 번호를 로그에 남김(\write 는 출력 때 펼쳐지므로 실제 쪽).
    -- 제목 글 안에 넣어야 제목과 본문 사이에 쪽 나눔 자리가 생기지 않는다.
    if IS_LATEX then
      local name = (chapter_names[chapter_no] or ''):gsub('[\\{}%%#%$&%^_~]', '')
      b.content:insert(1, pandoc.RawInline('latex',
        '\\texorpdfstring{\\sonachaptermark{' .. name .. '}}{}'))
    end
  end

  -- 2단 영역의 넓은 그림·표(두 단 폭) 자리. 논문 관례대로 쪽 맨 위가 원칙이다.
  --   chapter : 장 첫 쪽 맨 위(장 제목 위). 장의 첫 넓은 그림·표의 기본값
  --   early   : 장 첫 2단 구간 맨 앞에서 figure*/table* 로 정의 → 장 둘째 쪽 맨 위. 둘째의 기본값
  --   top     : 쓴 자리에서 figure*/table* → 쓴 쪽의 다음 쪽 맨 위. 셋째부터의 기본값
  --   here    : 쓴 자리에 전체 폭으로(2단을 끊고 넣음). 장 끝 그림이 다음 쪽에 혼자 남을 때 쓴다
  -- figure* 는 정의된 쪽이 아니라 다음 쪽 위로만 가므로, 장 글이 먼저 끝나면 그림만 있는 쪽이 생긴다.
  -- build.sh 가 그런 그림(장 글이 끝난 뒤 쪽에 놓인 것)을 경고한다.
  local function place_wide(b)
    wide_in_chapter = wide_in_chapter + 1
    local place = wide_place(b)
    if not place then
      place = (wide_in_chapter == 1) and 'chapter' or (wide_in_chapter == 2 and 'early' or 'top')
    end
    if place == 'chapter' and not chapter_top_idx then place = 'early' end
    if place == 'early' and not early_pos then place = 'top' end
    local mark = '\\sonawidemark{' .. chapter_no .. '}{' .. block_label(b) .. '}\n'
    if place == 'chapter' then
      local blocks = process(b, 'wide')
      blocks:insert(raw('\\par\\vspace{6pt}'))
      insert_at(chapter_top_idx + 1, blocks)
    elseif place == 'early' then
      insert_at(early_pos, process(b, 'widefloat', mark))
    elseif place == 'here' then
      end_two(false)
      out:extend(process(b, 'wide'))
      begin_two()
    else
      out:extend(process(b, 'widefloat', mark))
    end
  end

  local function handle(b)
    if b.t == 'Div' and b.classes:includes('onecolumn') then
      to_one_column()
      for _, ib in ipairs(b.content) do handle(ib) end
    elseif region == 'two' and is_wide(b) then
      -- 2단 영역의 넓은 그림·표: 두 단 전체 폭으로
      flush_refs()
      if IS_LATEX then
        place_wide(b)
      elseif IS_DOCX then
        out:insert(docx_marker('widestart'))
        out:extend(process(b, 'wide'))
        out:insert(docx_marker('wideend'))
      else
        out:extend(process(b, region))
      end
    elseif is_ref_heading(b) then
      flush_refs()
      in_refs = true
      chapter_break(b)
      out:insert(ref_heading(b))
    elseif in_refs and (b.t == 'Para' or b.t == 'Plain' or b.t == 'OrderedList') then
      refs = refs or {}
      for _, e in ipairs(ref_entries(b)) do table.insert(refs, e) end
    else
      flush_refs()
      if b.t == 'Header' then in_refs = false end
      chapter_break(b)
      out:extend(process(b, region))
    end
  end

  for _, b in ipairs(doc.blocks) do handle(b) end
  flush_refs()
  end_chapter_text()

  -- docx 작성기가 제목/저자/날짜/초록을 자동으로 넣지 않도록 비움
  for _, k in ipairs({ 'title', 'subtitle', 'author', 'date', 'abstract' }) do meta[k] = nil end
  return pandoc.Pandoc(out, meta)
end
