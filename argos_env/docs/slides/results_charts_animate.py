"""Add a PowerPoint 'Wipe (from left), by category' entrance to the chart on each chart slide.

Click 1 wipes in the chart frame (method names); then every bar wipes in automatically, one after the
other, top to bottom (After Previous). Usage: animate.py in.pptx out.pptx charts.json
"""
import json
import re
import shutil
import sys
import zipfile

src, dst, meta = sys.argv[1], sys.argv[2], json.load(open(sys.argv[3]))
BG_MS, BAR_MS = 500, 400


def effect(ids, spid, target, node, dur):
    a, b, c = next(ids), next(ids), next(ids)
    tgt = f'<p:tgtEl><p:spTgt spid="{spid}"><p:graphicEl>{target}</p:graphicEl></p:spTgt></p:tgtEl>'
    return (f'<p:par><p:cTn id="{a}" presetID="22" presetClass="entr" presetSubtype="8" fill="hold" grpId="0" nodeType="{node}">'
            f'<p:stCondLst><p:cond delay="0"/></p:stCondLst><p:childTnLst>'
            f'<p:set><p:cBhvr><p:cTn id="{b}" dur="1" fill="hold"><p:stCondLst><p:cond delay="0"/></p:stCondLst></p:cTn>{tgt}'
            f'<p:attrNameLst><p:attrName>style.visibility</p:attrName></p:attrNameLst></p:cBhvr><p:to><p:strVal val="visible"/></p:to></p:set>'
            f'<p:animEffect transition="in" filter="wipe(left)"><p:cBhvr><p:cTn id="{c}" dur="{dur}"/>{tgt}</p:cBhvr></p:animEffect>'
            f'</p:childTnLst></p:cTn></p:par>')


def timing(spid, n):
    counter = iter(range(5, 10000))
    groups = []
    bg = '<a:chart seriesIdx="-3" categoryIdx="-3" bldStep="gridLegend"/>'
    groups.append((0, effect(counter, spid, bg, "clickEffect", BG_MS)))
    t = BG_MS
    for k in range(n):
        cat = f'<a:chart seriesIdx="-4" categoryIdx="{k}" bldStep="category"/>'
        groups.append((t, effect(counter, spid, cat, "afterEffect", BAR_MS)))
        t += BAR_MS
    inner = "".join(f'<p:par><p:cTn id="{next(counter)}" fill="hold"><p:stCondLst><p:cond delay="{d}"/></p:stCondLst>'
                    f'<p:childTnLst>{e}</p:childTnLst></p:cTn></p:par>' for d, e in groups)
    return ('<p:timing><p:tnLst><p:par><p:cTn id="1" dur="indefinite" restart="never" nodeType="tmRoot"><p:childTnLst>'
            '<p:seq concurrent="1" nextAc="seek"><p:cTn id="2" dur="indefinite" nodeType="mainSeq"><p:childTnLst>'
            '<p:par><p:cTn id="3" fill="hold"><p:stCondLst><p:cond delay="indefinite"/></p:stCondLst><p:childTnLst>'
            f'{inner}'
            '</p:childTnLst></p:cTn></p:par>'
            '</p:childTnLst></p:cTn><p:prevCondLst><p:cond evt="onPrev" delay="0"><p:tgtEl><p:sldTgt/></p:tgtEl></p:cond></p:prevCondLst>'
            '<p:nextCondLst><p:cond evt="onNext" delay="0"><p:tgtEl><p:sldTgt/></p:tgtEl></p:cond></p:nextCondLst></p:seq>'
            '</p:childTnLst></p:cTn></p:par></p:tnLst>'
            f'<p:bldLst><p:bldGraphic spid="{spid}" grpId="0"><p:bldSub><a:bldChart bld="category"/></p:bldSub></p:bldGraphic></p:bldLst>'
            '</p:timing>')


shutil.copy(src, dst)
zin = zipfile.ZipFile(src)
items = {i.filename: zin.read(i.filename) for i in zin.infolist()}
for m in meta:
    name = f"ppt/slides/slide{m['slide']}.xml"
    xml = items[name].decode("utf-8")
    spid = re.search(r'<p:graphicFrame>\s*<p:nvGraphicFramePr>\s*<p:cNvPr id="(\d+)"', xml).group(1)
    assert "<p:timing>" not in xml
    xml = xml.replace("</p:clrMapOvr>", "</p:clrMapOvr>" + timing(spid, m["n"]), 1)
    items[name] = xml.encode("utf-8")
    print(f"slide {m['slide']}: chart spid {spid}, {m['n']} bars, {(BG_MS + BAR_MS * m['n']) / 1000:.1f} s")
with zipfile.ZipFile(dst, "w", zipfile.ZIP_DEFLATED) as z:
    for i in zin.infolist():
        z.writestr(i, items[i.filename])
