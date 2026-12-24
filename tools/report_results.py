#!/usr/bin/env python3
"""
report_results.py - results page for one test series (tests/test_<time>/), opened in the browser.

For every flight (real_off, real_on, test1_on, ...):
  * summary tiles: UWB error (median / 95 % horizontal, 95 % vertical), camera error at the photos,
    boards detected, duration, result
  * top view: true path (Gazebo) vs PX4 estimate vs UWB fixes, with boards and anchors
  * UWB error over time (horizontal and vertical) + histogram
  * altitude: true vs PX4 estimate vs setpoint
  * every inspection photo with its true camera error (along / lateral / vertical) and detection result
and, with 2+ flights, a comparison of the camera error per board.

  python ~/capstone_sim/tools/report_results.py                 # newest test folder
  python ~/capstone_sim/tools/report_results.py tests/test_20261218_115309
  python ~/capstone_sim/tools/report_results.py --no-open      # only write report.html
Pure Python (no matplotlib): writes <test folder>/report.html, works offline.
"""
import argparse
import csv
import json
import math
import re
import statistics
import subprocess
import sys
from datetime import datetime
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent


def pct(vals, q):
    v = sorted(vals)
    return v[int(q * (len(v) - 1))] if v else None


def r(x, nd=1):
    return None if x is None else round(x, nd)


def read_csv(path):
    with open(path) as f:
        return list(csv.DictReader(f))


def flight_data(test_dir, tag, gt_cache):
    """Collect everything for one flight. Returns dict or None."""
    fdir = test_dir / tag
    res_p = fdir / "results.json"
    if not res_p.exists():
        return None
    res = json.loads(res_p.read_text())
    uwb_txt = (test_dir / f"{tag}_uwb.txt").read_text() if (test_dir / f"{tag}_uwb.txt").exists() else ""
    m_log = re.search(r"Log: (\S+\.csv)", uwb_txt)
    m_world = re.search(r"/world/([^/]+)/", uwb_txt)
    world = m_world.group(1) if m_world else "factory_v3"
    if world not in gt_cache:
        gp = ROOT / "world_gen" / f"{world}_ground_truth.json"
        gt_cache[world] = json.loads(gp.read_text()) if gp.exists() else {}
    gt = gt_cache[world]
    pad = gt.get("launch_pad_enu", [0, 0, 0])

    # mission start on the UWB log's clock: flight_log.csv is written until the end of the mission,
    # so start = its modification time - its last t (time-zone proof; "started" is local time).
    t_start = datetime.fromisoformat(res["started"]).timestamp()
    flp = fdir / "flight_log.csv"
    if flp.exists():
        last_t = None
        with open(flp) as f:
            for row in csv.DictReader(f):
                last_t = row.get("t") or last_t
        if last_t:
            t_start = flp.stat().st_mtime - float(last_t)
    out = {"tag": tag, "world": world, "align": res.get("align"), "completed": res.get("completed"),
           "abort": res.get("abort"), "duration": res.get("duration_s"), "started": res["started"]}

    # --- UWB log: true vs UWB position (pad-relative NED, alt up), 30 Hz -> 10 Hz for the charts
    uwb = {"t": [], "true_n": [], "true_e": [], "true_alt": [], "uwb_n": [], "uwb_e": [], "uwb_alt": [],
           "h_err": [], "v_err": []}
    hs, vs = [], []
    if m_log:
        lp = Path(m_log.group(1))
        if not lp.exists():                                   # folder moved: look next to this script
            lp = ROOT / "uwb" / "logs" / Path(m_log.group(1)).name
        if lp.exists():
            for i, row in enumerate(read_csv(lp)):
                try:
                    t = float(row["t"]) - t_start
                    tn, te, ta = float(row["true_n"]), float(row["true_e"]), float(row["true_alt"])
                    un, ue, ua = float(row["uwb_n"]), float(row["uwb_e"]), float(row["uwb_alt"])
                except (ValueError, KeyError):
                    continue
                h, v = math.hypot(un - tn, ue - te) * 100, abs(ua - ta) * 100
                hs.append(h)
                vs.append(v)
                if i % 3 == 0:
                    for k, val in zip(uwb, (t, tn, te, ta, un, ue, ua, h, v)):
                        uwb[k].append(round(val, 3 if k != "t" else 2))
    out["uwb"] = uwb
    out["uwb_stats"] = {"h_med": r(statistics.median(hs)) if hs else None, "h_95": r(pct(hs, 0.95)),
                        "v_med": r(statistics.median(vs)) if vs else None, "v_95": r(pct(vs, 0.95)),
                        "n": len(hs)}
    out["h_hist"] = hs[::3]

    # --- PX4 flight log: estimate + setpoint (20 Hz -> 10 Hz)
    fl = {"t": [], "n": [], "e": [], "alt": [], "sp_alt": [], "phase": []}
    alt0 = None                    # PX4 altitude on the pad (the mission subtracts it too: heights above floor)
    if (fdir / "flight_log.csv").exists():
        for i, row in enumerate(read_csv(fdir / "flight_log.csv")):
            if alt0 is None:
                try:
                    alt0 = float(row["alt"])
                except ValueError:
                    pass
            if i % 2:
                continue
            try:
                vals = [float(row["t"]), float(row["n"]), float(row["e"]), float(row["alt"])]
            except ValueError:
                continue
            sp = row.get("sp_alt", "nan")
            fl["t"].append(round(vals[0], 2))
            fl["n"].append(round(vals[1], 3))
            fl["e"].append(round(vals[2], 3))
            fl["alt"].append(round(vals[3] - (alt0 or 0), 3))
            fl["sp_alt"].append(None if sp in ("nan", "") else round(float(sp) - (alt0 or 0), 3))
            fl["phase"].append(row.get("phase", ""))
    out["flight"] = fl

    # --- photos
    photos, cam_errs = [], []
    for b in res.get("boards", []):
        for kind in ("coarse", "closeup"):
            p = b.get(kind)
            if not p:
                continue
            name = Path(p.get("photo", "")).name
            det = name.replace(".png", "_det.png")
            img = f"{tag}/{det}" if (fdir / det).exists() else (f"{tag}/{name}" if (fdir / name).exists() else "")
            tr = p.get("truth") or {}
            if tr and kind == "coarse":
                cam_errs.append(tr["cam_err_m"] * 100)
            photos.append({
                "board": b.get("board"), "kind": "overview 1.0 m" if kind == "coarse" else "close-up",
                "img": img, "detected": bool(p.get("ok")), "bolts": p.get("bolts_visible"),
                "cam_err": r(tr.get("cam_err_m", 0) * 100) if tr else None,
                "along": r(tr.get("along_m", 0) * 100) if tr else None,
                "lateral": r(tr.get("lateral_m", 0) * 100) if tr else None,
                "vertical": r(tr.get("vertical_m", 0) * 100) if tr else None,
                "offset_mm": [round(v) for v in p["centre_offset_mm"]] if p.get("ok") else None,
            })
    out["photos"] = photos
    out["cam_err_mean"] = r(statistics.mean(cam_errs)) if cam_errs else None
    out["detected"] = f"{sum(p['detected'] for p in photos)}/{len(photos)}"

    # --- map markers (pad-relative NED)
    out["boards"] = [{"label": b["key"], "n": b["center_ned"][0], "e": b["center_ned"][1]}
                     for b in gt.get("boards", []) if "center_ned" in b]
    out["anchors"] = [{"label": a["name"], "n": a["pos"][1] - pad[1], "e": a["pos"][0] - pad[0], "z": a["pos"][2]}
                      for a in gt.get("uwb_anchors", [])]
    return out


PAGE = r"""<!DOCTYPE html>
<html lang="en"><head><meta charset="utf-8"><title>Test results __TITLE__</title>
<meta name="viewport" content="width=device-width, initial-scale=1">
<style>
.viz-root{color-scheme:light;--surface-0:#f6f6f4;--surface-1:#ffffff;--text-primary:#191919;--text-secondary:#666;
 --grid:#e6e6e6;--axis:#bdbdbd;--series-1:#257de0;--series-2:#f47230;--series-3:#00b894;--good:#008a17;--bad:#c9302c;--marker:#444}
@media (prefers-color-scheme:dark){:root:where(:not([data-theme="light"])) .viz-root{color-scheme:dark;--surface-0:#111;
 --surface-1:#191919;--text-primary:#efefef;--text-secondary:#9c9c9c;--grid:#2c2c2c;--axis:#555;--series-1:#338ced;
 --series-2:#e76624;--series-3:#00a888;--good:#0aac23;--bad:#eb6263;--marker:#bbb}}
body{margin:0;font:14px/1.45 -apple-system,BlinkMacSystemFont,"Segoe UI",sans-serif}
.viz-root{background:var(--surface-0);color:var(--text-primary);min-height:100vh;padding:24px 28px 60px}
h1{font-size:22px;margin:0 0 4px}h2{font-size:16px;margin:28px 0 10px}.sub{color:var(--text-secondary)}
.tabs{display:flex;gap:6px;margin:18px 0}.tabs button{font:inherit;padding:6px 14px;border-radius:8px;border:1px solid var(--axis);
 background:var(--surface-1);color:var(--text-primary);cursor:pointer}.tabs button.on{border-color:var(--series-1);box-shadow:inset 0 -2px 0 var(--series-1)}
.tiles{display:grid;grid-template-columns:repeat(4,1fr);gap:10px}@media (max-width:800px){.tiles{grid-template-columns:repeat(2,1fr)}}
.tile{background:var(--surface-1);border-radius:10px;padding:12px 14px}.tile .v{font-size:24px;font-weight:600}
.tile .l{color:var(--text-secondary);font-size:12px}.grid2{display:grid;grid-template-columns:1fr 1fr;gap:14px}
@media (max-width:1000px){.grid2{grid-template-columns:1fr}}
.card{background:var(--surface-1);border-radius:10px;padding:14px;position:relative}.card h3{font-size:14px;margin:0 0 2px}
.card .note{color:var(--text-secondary);font-size:12px;margin-bottom:6px}
.legend{display:flex;gap:14px;font-size:12px;color:var(--text-secondary);margin:4px 0 2px}.legend i{display:inline-block;width:14px;height:3px;
 border-radius:2px;vertical-align:middle;margin-right:5px}.legend i.dot{width:8px;height:8px;border-radius:50%}
svg{display:block;width:100%;height:auto;overflow:visible}svg text{fill:var(--text-secondary);font-size:11px}
.tip{position:absolute;pointer-events:none;background:var(--surface-1);border:1px solid var(--axis);border-radius:6px;padding:5px 8px;
 font-size:12px;display:none;white-space:nowrap;box-shadow:0 2px 8px rgba(0,0,0,.15);z-index:5}
table{border-collapse:collapse;width:100%;background:var(--surface-1);border-radius:10px;overflow:hidden}
th,td{padding:7px 10px;text-align:left;border-bottom:1px solid var(--grid);font-size:13px}th{color:var(--text-secondary);font-weight:500}
td.num{text-align:right;font-variant-numeric:tabular-nums}.ok{color:var(--good)}.no{color:var(--bad)}
.photos{display:grid;grid-template-columns:repeat(auto-fill,minmax(260px,1fr));gap:12px}
.photo{background:var(--surface-1);border-radius:10px;overflow:hidden}.photo img{width:100%;display:block;cursor:zoom-in}
.photo div{padding:8px 10px;font-size:12px}.photo b{font-size:13px}
</style></head><body><div class="viz-root">
<h1>Simulation results</h1><div class="sub" id="sub"></div>
<div class="tabs" id="tabs"></div>
<div id="flight"></div>
<div id="compare"></div>
</div>
<script>
const DATA = __DATA__;
const css = v => `var(--${v})`;
const fmt = (x, d=1) => x == null ? "–" : (+x).toFixed(d);

function niceTicks(lo, hi, n=6){ if(hi<=lo){hi=lo+1;} const raw=(hi-lo)/n, mag=10**Math.floor(Math.log10(raw));
  const step=[1,2,2.5,5,10].map(s=>s*mag).find(s=>s>=raw); const t=[]; for(let v=Math.ceil(lo/step)*step; v<=hi+1e-9; v+=step) t.push(+v.toFixed(10)); return t; }

// chart(el, {series:[{name,color,x:[],y:[],type:'line'|'dot'}], markers:[{x,y,label,shape}], xlabel, ylabel, equal, ymin0, unit})
function chart(el, o){
  const W=640, H=o.equal?520:300, m={l:52,r:14,t:10,b:38};
  let xs=[], ys=[]; o.series.forEach(s=>s.x.forEach((x,i)=>{ if(s.y[i]!=null){xs.push(x); ys.push(s.y[i]);} }));
  (o.markers||[]).forEach(p=>{xs.push(p.x); ys.push(p.y);});
  if(!xs.length){ el.innerHTML += '<div class="note">no data</div>'; return; }
  let x0=Math.min(...xs), x1=Math.max(...xs), y0=o.ymin0?0:Math.min(...ys), y1=Math.max(...ys);
  const px=(x1-x0||1)*0.04, py=(y1-y0||1)*0.06; x0-=px; x1+=px; if(!o.ymin0) y0-=py; y1+=py;
  const iw=W-m.l-m.r, ih=H-m.t-m.b;
  if(o.equal){ const sx=iw/(x1-x0), sy=ih/(y1-y0); if(sx>sy){const c=(x0+x1)/2, h=iw/sy/2; x0=c-h; x1=c+h;} else {const c=(y0+y1)/2, h=ih/sx/2; y0=c-h; y1=c+h;} }
  const X=v=>m.l+(v-x0)/(x1-x0)*iw, Y=v=>m.t+ih-(v-y0)/(y1-y0)*ih;
  let g='';
  niceTicks(y0,y1,5).forEach(t=>{ g+=`<line x1="${m.l}" x2="${W-m.r}" y1="${Y(t)}" y2="${Y(t)}" stroke="${css('grid')}"/>`+
     `<text x="${m.l-6}" y="${Y(t)+4}" text-anchor="end">${t}</text>`; });
  niceTicks(x0,x1,7).forEach(t=>{ g+=`<line x1="${X(t)}" x2="${X(t)}" y1="${m.t}" y2="${m.t+ih}" stroke="${css('grid')}" opacity="${o.equal?1:0}"/>`+
     `<text x="${X(t)}" y="${H-m.b+16}" text-anchor="middle">${t}</text>`; });
  g+=`<line x1="${m.l}" x2="${W-m.r}" y1="${m.t+ih}" y2="${m.t+ih}" stroke="${css('axis')}"/>`;
  g+=`<text x="${m.l+iw/2}" y="${H-4}" text-anchor="middle">${o.xlabel}</text>`;
  g+=`<text transform="translate(12,${m.t+ih/2}) rotate(-90)" text-anchor="middle">${o.ylabel}</text>`;
  o.series.forEach(s=>{
    if(s.type==='dot'){ s.x.forEach((x,i)=>{ if(s.y[i]!=null) g+=`<circle cx="${X(x).toFixed(1)}" cy="${Y(s.y[i]).toFixed(1)}" r="1.6" fill="${css(s.color)}" opacity="0.45"/>`; }); }
    else { let d='', pen=false; s.x.forEach((x,i)=>{ const y=s.y[i]; if(y==null){pen=false; return;} d+=(pen?'L':'M')+X(x).toFixed(1)+','+Y(y).toFixed(1); pen=true; });
      g+=`<path d="${d}" fill="none" stroke="${css(s.color)}" stroke-width="2" stroke-linejoin="round" ${s.dash?'stroke-dasharray="5 4"':''}/>`; }
  });
  (o.markers||[]).forEach(p=>{ const cx=X(p.x), cy=Y(p.y);
    g+= p.shape==='sq' ? `<rect x="${cx-5}" y="${cy-5}" width="10" height="10" rx="2" fill="none" stroke="${css('marker')}" stroke-width="2"/>`
                       : `<path d="M${cx},${cy-7}L${cx+6},${cy+5}L${cx-6},${cy+5}Z" fill="${css('marker')}"/>`;
    g+=`<text x="${cx+9}" y="${cy+4}" style="fill:var(--text-primary)">${p.label}</text>`; });
  g+=`<line class="xh" y1="${m.t}" y2="${m.t+ih}" stroke="${css('axis')}" display="none"/><circle class="hp" r="4" fill="none" stroke="${css('text-primary')}" stroke-width="2" display="none"/>`;
  const leg = '<div class="legend">'+o.series.map(s=>`<span><i class="${s.type==='dot'?'dot':''}" style="background:${css(s.color)}"></i>${s.name}</span>`).join('')+'</div>';
  el.insertAdjacentHTML('beforeend', leg+`<svg viewBox="0 0 ${W} ${H}">${g}<rect x="${m.l}" y="${m.t}" width="${iw}" height="${ih}" fill="transparent"/></svg><div class="tip"></div>`);
  const svg=el.querySelector('svg:last-of-type'), tip=el.querySelector('.tip:last-of-type'), xh=svg.querySelector('.xh'), hp=svg.querySelector('.hp');
  svg.addEventListener('mousemove', ev=>{
    const b=svg.getBoundingClientRect(), mx=(ev.clientX-b.left)/b.width*W, my=(ev.clientY-b.top)/b.height*H;
    let best=null;
    o.series.forEach(s=>s.x.forEach((x,i)=>{ const y=s.y[i]; if(y==null) return;
      const d = o.equal ? Math.hypot(X(x)-mx, Y(y)-my) : Math.abs(X(x)-mx)*4+Math.abs(Y(y)-my)*0.2;
      if(!best||d<best.d) best={d,x,y,s,i}; }));
    if(!best){return;}
    hp.setAttribute('cx',X(best.x)); hp.setAttribute('cy',Y(best.y)); hp.setAttribute('display','');
    if(!o.equal){ xh.setAttribute('x1',X(best.x)); xh.setAttribute('x2',X(best.x)); xh.setAttribute('display',''); }
    let html = o.equal ? `<b>${best.s.name}</b><br>n ${fmt(best.y,2)} m · e ${fmt(best.x,2)} m`
      : `<b>${o.xlabel.split(' ')[0]} ${fmt(best.x,1)}</b><br>`+o.series.map(s=>{ let j=0,bd=1e9; s.x.forEach((x,i)=>{const dd=Math.abs(x-best.x); if(dd<bd&&s.y[i]!=null){bd=dd;j=i;}});
          return `<span style="color:${css(s.color)}">■</span> ${s.name}: ${fmt(s.y[j],o.dec??1)} ${o.unit||''}`; }).join('<br>');
    tip.innerHTML=html; tip.style.display='block';
    const er=el.getBoundingClientRect(); let lx=ev.clientX-er.left+14; if(lx>er.width-170) lx-=190; tip.style.left=lx+'px'; tip.style.top=(ev.clientY-er.top-10)+'px';
  });
  svg.addEventListener('mouseleave', ()=>{ tip.style.display='none'; xh.setAttribute('display','none'); hp.setAttribute('display','none'); });
}

function hist(el, vals, unit){
  if(!vals.length){ el.innerHTML+='<div class="note">no data</div>'; return; }
  const W=640,H=260,m={l:52,r:14,t:10,b:38}, iw=W-m.l-m.r, ih=H-m.t-m.b;
  const hi=Math.min(Math.max(...vals), [...vals].sort((a,b)=>a-b)[Math.floor(vals.length*0.995)]*1.1), bw=Math.max(1, Math.ceil(hi/24));
  const nb=Math.ceil(hi/bw)||1, c=new Array(nb).fill(0); vals.forEach(v=>c[Math.min(nb-1,Math.floor(v/bw))]++);
  const tot=vals.length, mx=Math.max(...c)/tot*100, X=i=>m.l+i/nb*iw, Y=v=>m.t+ih-v/mx*ih;
  let g=''; niceTicks(0,mx,4).forEach(t=>{g+=`<line x1="${m.l}" x2="${W-m.r}" y1="${Y(t)}" y2="${Y(t)}" stroke="${css('grid')}"/><text x="${m.l-6}" y="${Y(t)+4}" text-anchor="end">${t}%</text>`;});
  c.forEach((n,i)=>{ const p=n/tot*100, x=X(i)+1, w=iw/nb-2, y=Y(p), h=m.t+ih-y;
    g+=`<path d="M${x},${m.t+ih}V${y+Math.min(4,h)}q0,-4 4,-4h${Math.max(0,w-8)}q4,0 4,4V${m.t+ih}Z" fill="${css('series-1')}"><title>${i*bw}–${(i+1)*bw} ${unit}: ${p.toFixed(1)} % of fixes</title></path>`; });
  niceTicks(0,nb*bw,6).forEach(t=>{ g+=`<text x="${m.l+t/(nb*bw)*iw}" y="${H-m.b+16}" text-anchor="middle">${t}</text>`; });
  g+=`<line x1="${m.l}" x2="${W-m.r}" y1="${m.t+ih}" y2="${m.t+ih}" stroke="${css('axis')}"/><text x="${m.l+iw/2}" y="${H-4}" text-anchor="middle">horizontal UWB error (${unit})</text>`;
  el.insertAdjacentHTML('beforeend', `<svg viewBox="0 0 ${W} ${H}">${g}</svg>`);
}

function tile(v, l){ return `<div class="tile"><div class="v">${v}</div><div class="l">${l}</div></div>`; }

function showFlight(f){
  const s=f.uwb_stats, root=document.getElementById('flight');
  root.innerHTML = `<div class="tiles">
    ${tile(f.completed?'<span class="ok">Completed</span>':'<span class="no">Aborted</span>', f.completed?'mission result':(f.abort||''))}
    ${tile(fmt(s.h_med)+' cm','UWB horizontal error, median')}${tile(fmt(s.h_95)+' cm','UWB horizontal error, 95 %')}
    ${tile(fmt(s.v_95)+' cm','UWB vertical error, 95 %')}${tile(fmt(f.cam_err_mean)+' cm','true camera error at the overview photos (mean)')}
    ${tile(f.detected,'photos with the board detected')}${tile(fmt(f.duration,0)+' s','flight duration')}
    ${tile(f.align?'On':'Off','camera centring (OpenCV)')}</div>
  <div class="grid2">
   <div class="card" id="c-map"><h3>Top view</h3><div class="note">Pad = (0, 0). Squares = boards, triangles = UWB anchors. Hover for positions.</div></div>
   <div class="card" id="c-err"><h3>UWB error over time</h3><div class="note">Distance between the UWB fix and the true position. t = 0 at mission start.</div></div>
   <div class="card" id="c-alt"><h3>Altitude</h3><div class="note">Height above the pad: truth vs PX4 estimate vs commanded setpoint.</div></div>
   <div class="card" id="c-hist"><h3>Distribution of the horizontal UWB error</h3><div class="note">${s.n} fixes. Hover a bar for its share.</div></div>
  </div>
  <h2>Inspection photos</h2>
  <table><thead><tr><th>Board</th><th>Photo</th><th>Board detected</th><th class="num">Bolts in view</th><th class="num">True camera error (cm)</th>
   <th class="num">along</th><th class="num">lateral</th><th class="num">vertical</th><th class="num">Offset in photo (mm)</th></tr></thead><tbody>
   ${f.photos.map(p=>`<tr><td>${p.board}</td><td>${p.kind}</td><td class="${p.detected?'ok':'no'}">${p.detected?'✓ yes':'✗ no'}</td>
     <td class="num">${p.bolts??'–'}</td><td class="num">${fmt(p.cam_err)}</td><td class="num">${fmt(p.along)}</td><td class="num">${fmt(p.lateral)}</td>
     <td class="num">${fmt(p.vertical)}</td><td class="num">${p.offset_mm?p.offset_mm.join(', '):'–'}</td></tr>`).join('')}</tbody></table>
  <h2>Photos</h2><div class="photos">${f.photos.filter(p=>p.img).map(p=>`<div class="photo"><a href="${p.img}" target="_blank"><img src="${p.img}" loading="lazy"></a>
     <div><b>${p.board} · ${p.kind}</b><br>true error ${fmt(p.cam_err)} cm · ${p.detected?'<span class="ok">board detected</span>':'<span class="no">no board detected</span>'}</div></div>`).join('')}</div>`;
  const u=f.uwb, fl=f.flight;
  chart(document.getElementById('c-map'), {equal:true, xlabel:'east e (m)', ylabel:'north n (m)', series:[
      {name:'UWB fixes', color:'series-3', type:'dot', x:u.uwb_e, y:u.uwb_n},
      {name:'True path (Gazebo)', color:'series-1', x:u.true_e, y:u.true_n},
      {name:'PX4 estimate', color:'series-2', x:fl.e, y:fl.n, dash:true}],
    markers:[...f.boards.map(b=>({x:b.e,y:b.n,label:b.label,shape:'sq'})), ...f.anchors.map(a=>({x:a.e,y:a.n,label:a.label+' ('+a.z+' m)'}))]});
  chart(document.getElementById('c-err'), {xlabel:'t (s)', ylabel:'error (cm)', ymin0:true, unit:'cm', series:[
      {name:'horizontal', color:'series-1', x:u.t, y:u.h_err}, {name:'vertical', color:'series-2', x:u.t, y:u.v_err}]});
  chart(document.getElementById('c-alt'), {xlabel:'t (s)', ylabel:'altitude (m)', unit:'m', dec:2, series:[
      {name:'True', color:'series-1', x:u.t, y:u.true_alt}, {name:'PX4 estimate', color:'series-2', x:fl.t, y:fl.alt},
      {name:'Setpoint', color:'series-3', x:fl.t, y:fl.sp_alt, dash:true}]});
  hist(document.getElementById('c-hist'), f.h_hist, 'cm');
}

function compare(){
  const fl=DATA.flights; if(fl.length<2) return;
  const boards=[...new Set(fl.flatMap(f=>f.photos.filter(p=>p.kind.startsWith('overview')).map(p=>p.board)))];
  const rows=boards.map(b=>`<tr><td>${b}</td>${fl.map(f=>{const p=f.photos.find(q=>q.board===b&&q.kind.startsWith('overview'));
     return `<td class="num">${p?fmt(p.cam_err):'–'}</td><td class="${p&&p.detected?'ok':'no'}">${p?(p.detected?'✓':'✗'):'–'}</td>`;}).join('')}</tr>`).join('');
  document.getElementById('compare').innerHTML = `<h2>Comparison between flights (overview photos)</h2>
   <table><thead><tr><th>Board</th>${fl.map(f=>`<th class="num">${f.tag}: true camera error (cm)</th><th>detected</th>`).join('')}</tr></thead>
   <tbody>${rows}<tr><td><b>UWB horiz. median / 95 %</b></td>${fl.map(f=>`<td class="num">${fmt(f.uwb_stats.h_med)} / ${fmt(f.uwb_stats.h_95)}</td><td></td>`).join('')}</tr></tbody></table>`;
}

document.getElementById('sub').textContent = `${DATA.test} · world ${DATA.flights[0]?.world||'?'} · ${DATA.flights.length} flight(s)` + (DATA.missing.length?` · no results for: ${DATA.missing.join(', ')}`:'');
const tabs=document.getElementById('tabs');
DATA.flights.forEach((f,i)=>{ const b=document.createElement('button'); b.textContent=`${f.tag} (centring ${f.align?'on':'off'})`;
  b.onclick=()=>{ [...tabs.children].forEach(c=>c.classList.remove('on')); b.classList.add('on'); showFlight(f); }; tabs.appendChild(b); if(i===0) b.click(); });
compare();
</script></body></html>"""


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("test_dir", nargs="?", help="tests/test_<time> (default: newest)")
    ap.add_argument("--no-open", action="store_true")
    a = ap.parse_args()
    if a.test_dir:
        test_dir = Path(a.test_dir).expanduser().resolve()
    else:
        dirs = sorted((ROOT / "tests").glob("test_*"))
        if not dirs:
            sys.exit("No test folders in ~/capstone_sim/tests")
        test_dir = dirs[-1]
    tags = sorted({p.name[:-len("_mission.txt")] for p in test_dir.glob("*_mission.txt")})
    gt_cache, flights, missing = {}, [], []
    for tag in tags:
        f = flight_data(test_dir, tag, gt_cache)
        (flights.append(f) if f else missing.append(tag))
    if not flights:
        sys.exit(f"No finished flights in {test_dir} (no <tag>/results.json)")
    data = {"test": test_dir.name, "flights": flights, "missing": missing}
    out = test_dir / "report.html"
    out.write_text(PAGE.replace("__TITLE__", test_dir.name).replace("__DATA__", json.dumps(data, separators=(",", ":"))))
    print(f"Report: {out}")
    if missing:
        print(f"(no results for: {', '.join(missing)})")
    if not a.no_open and sys.platform == "darwin":
        subprocess.run(["open", str(out)])


if __name__ == "__main__":
    main()
