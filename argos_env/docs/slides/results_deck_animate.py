"""Wipe-in, by series, for the scatter on slide 1 in three clicks:
  click 1 - axes, then the optimum ring
  click 2 - every other method, one after another (After Previous)
  click 3 - CBBA
Usage: animate_scatter.py in.pptx out.pptx n_series
"""
import re
import sys
import zipfile

src, dst, n = sys.argv[1], sys.argv[2], int(sys.argv[3])
BG_MS, DOT_MS = 500, 450
ids = iter(range(4, 100000))


def effect(spid, target, node, dur):
    a, b, c = next(ids), next(ids), next(ids)
    tgt = f'<p:tgtEl><p:spTgt spid="{spid}"><p:graphicEl>{target}</p:graphicEl></p:spTgt></p:tgtEl>'
    return (f'<p:par><p:cTn id="{a}" presetID="22" presetClass="entr" presetSubtype="8" fill="hold" grpId="0" nodeType="{node}">'
            f'<p:stCondLst><p:cond delay="0"/></p:stCondLst><p:childTnLst>'
            f'<p:set><p:cBhvr><p:cTn id="{b}" dur="1" fill="hold"><p:stCondLst><p:cond delay="0"/></p:stCondLst></p:cTn>{tgt}'
            f'<p:attrNameLst><p:attrName>style.visibility</p:attrName></p:attrNameLst></p:cBhvr><p:to><p:strVal val="visible"/></p:to></p:set>'
            f'<p:animEffect transition="in" filter="wipe(left)"><p:cBhvr><p:cTn id="{c}" dur="{dur}"/>{tgt}</p:cBhvr></p:animEffect>'
            f'</p:childTnLst></p:cTn></p:par>')


def click(steps):
    """steps: [(target, dur)]; first is the click, the rest follow After Previous."""
    out, t = [], 0
    for k, (target, dur) in enumerate(steps):
        e = effect(SPID, target, "clickEffect" if k == 0 else "afterEffect", dur)
        out.append(f'<p:par><p:cTn id="{next(ids)}" fill="hold"><p:stCondLst><p:cond delay="{t}"/></p:stCondLst>'
                   f'<p:childTnLst>{e}</p:childTnLst></p:cTn></p:par>')
        t += dur
    return (f'<p:par><p:cTn id="{next(ids)}" fill="hold"><p:stCondLst><p:cond delay="indefinite"/></p:stCondLst>'
            f'<p:childTnLst>{"".join(out)}</p:childTnLst></p:cTn></p:par>')


ser = lambda k: f'<a:chart seriesIdx="{k}" categoryIdx="-3" bldStep="series"/>'
zin = zipfile.ZipFile(src)
items = {i.filename: zin.read(i.filename) for i in zin.infolist()}
name = "ppt/slides/slide1.xml"
xml = items[name].decode("utf-8")
SPID = re.search(r'<p:graphicFrame>\s*<p:nvGraphicFramePr>\s*<p:cNvPr id="(\d+)"', xml).group(1)
clicks = [
    [('<a:chart seriesIdx="-3" categoryIdx="-3" bldStep="gridLegend"/>', BG_MS), (ser(0), DOT_MS)],
    [(ser(k), DOT_MS) for k in range(1, n - 1)],
    [(ser(n - 1), 700)],
]
timing = ('<p:timing><p:tnLst><p:par><p:cTn id="1" dur="indefinite" restart="never" nodeType="tmRoot"><p:childTnLst>'
          '<p:seq concurrent="1" nextAc="seek"><p:cTn id="2" dur="indefinite" nodeType="mainSeq"><p:childTnLst>'
          + "".join(click(c) for c in clicks) +
          '</p:childTnLst></p:cTn><p:prevCondLst><p:cond evt="onPrev" delay="0"><p:tgtEl><p:sldTgt/></p:tgtEl></p:cond></p:prevCondLst>'
          '<p:nextCondLst><p:cond evt="onNext" delay="0"><p:tgtEl><p:sldTgt/></p:tgtEl></p:cond></p:nextCondLst></p:seq>'
          '</p:childTnLst></p:cTn></p:par></p:tnLst>'
          f'<p:bldLst><p:bldGraphic spid="{SPID}" grpId="0"><p:bldSub><a:bldChart bld="series"/></p:bldSub></p:bldGraphic></p:bldLst>'
          '</p:timing>')
assert "<p:timing>" not in xml and "</p:clrMapOvr>" in xml
xml = xml.replace("</p:clrMapOvr>", "</p:clrMapOvr>" + timing, 1)
items[name] = xml.encode("utf-8")
with zipfile.ZipFile(dst, "w", zipfile.ZIP_DEFLATED) as z:
    for i in zin.infolist():
        z.writestr(i, items[i.filename])
print(f"slide 1: chart spid {SPID}, {n} series in 3 clicks")
