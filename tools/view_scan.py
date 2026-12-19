#!/usr/bin/env python3
"""
View a scan on the laptop.

  python tools/view_scan.py                       # newest scan in ./scans
  python tools/view_scan.py scans/scan_xxx        # a specific scan
  python tools/view_scan.py --png                 # also write preview/views.png (top/front/side plots)

Writes <scan>/viewer.html (the point cloud embedded, opens in any browser, drag to orbit,
scroll to zoom, right-drag to pan) and opens it. Needs internet once to load three.js.
"""
import argparse
import base64
import glob
import json
import os
import webbrowser

import numpy as np

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))


def read_ply(path):
    b = open(path, "rb").read()
    h = b.index(b"end_header\n") + 11
    n = int([l for l in b[:h].decode().split("\n") if l.startswith("element vertex")][0].split()[-1])
    a = np.frombuffer(b[h:], dtype=[("x", "<f4"), ("y", "<f4"), ("z", "<f4"),
                                    ("r", "u1"), ("g", "u1"), ("b", "u1")], count=n)
    return np.stack([a["x"], a["y"], a["z"]], 1).astype(np.float32), np.stack([a["r"], a["g"], a["b"]], 1)


def write_png(scan, P, C, center, cams):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    os.makedirs(os.path.join(scan, "preview"), exist_ok=True)
    fig, ax = plt.subplots(1, 3, figsize=(21, 7), facecolor="k")
    for A, (i, j, t) in zip(ax, [(0, 2, "Top"), (0, 1, "Front"), (2, 1, "Side")]):
        A.set_facecolor("k")
        A.scatter(P[:, i], P[:, j], c=C / 255, s=0.8, lw=0)
        if len(cams):
            A.plot(cams[:, i], cams[:, j], "-", c="cyan", lw=1, alpha=0.7)
        A.set_title(t, color="w"); A.set_aspect("equal"); A.tick_params(colors="w")
        if j == 2:
            A.invert_yaxis()
    plt.tight_layout()
    out = os.path.join(scan, "preview", "views.png")
    plt.savefig(out, dpi=80, facecolor="k")
    print("wrote", out)


HTML = r"""<!DOCTYPE html>
<html><head><meta charset="utf-8"><title>__TITLE__</title>
<style>
 html,body{margin:0;height:100%;background:#0b0c10;color:#ddd;font:13px system-ui,sans-serif;overflow:hidden}
 #ui{position:absolute;top:10px;left:10px;background:#000a;padding:10px 12px;border-radius:8px;line-height:1.9}
 #ui b{color:#fff} select,input{vertical-align:middle}
 #help{position:absolute;bottom:10px;left:10px;opacity:.6}
</style>
<script type="importmap">{"imports":{"three":"https://cdn.jsdelivr.net/npm/three@0.160.0/build/three.module.js",
 "three/addons/":"https://cdn.jsdelivr.net/npm/three@0.160.0/examples/jsm/"}}</script>
</head><body>
<div id="ui"><b>__TITLE__</b><br>__STATS__<br>
 Colour <select id="mode"><option value="cam">camera</option><option value="h">height</option><option value="real">camera-coloured only</option></select>
 &nbsp;Size <input id="size" type="range" min="1" max="12" value="3">
 <br><label><input id="path" type="checkbox" checked> phone path</label>
 &nbsp;<label><input id="crop" type="checkbox"> crop to object (<span id="cr"></span> m)</label>
 <input id="roi" type="range" min="0.05" max="3" step="0.05" value="__ROI__">
</div>
<div id="help">drag = orbit · right-drag = pan · scroll = zoom · double-click = re-centre on a point</div>
<script type="module">
import * as THREE from 'three';
import {OrbitControls} from 'three/addons/controls/OrbitControls.js';
const b64=s=>Uint8Array.from(atob(s),c=>c.charCodeAt(0));
const P=new Float32Array(b64("__POS__").buffer), C=b64("__COL__"), CAM=new Float32Array(b64("__CAM__").buffer);
const n=P.length/3;
const scene=new THREE.Scene(), renderer=new THREE.WebGLRenderer({antialias:true});
renderer.setPixelRatio(devicePixelRatio); document.body.appendChild(renderer.domElement);
const camera=new THREE.PerspectiveCamera(55,1,0.005,100);
const ctl=new OrbitControls(camera,renderer.domElement); ctl.enableDamping=true;
let ymin=1e9,ymax=-1e9; for(let i=0;i<n;i++){const y=P[3*i+1]; if(y<ymin)ymin=y; if(y>ymax)ymax=y;}
const geo=new THREE.BufferGeometry(); geo.setAttribute('position',new THREE.BufferAttribute(P,3));
const camCol=new Float32Array(n*3), hCol=new Float32Array(n*3), col=new Float32Array(n*3), tmp=new THREE.Color();
for(let i=0;i<n;i++){camCol.set([C[3*i]/255,C[3*i+1]/255,C[3*i+2]/255],3*i);
 tmp.setHSL(0.66*(1-(P[3*i+1]-ymin)/Math.max(1e-6,ymax-ymin)),0.9,0.55); hCol.set([tmp.r,tmp.g,tmp.b],3*i);}
geo.setAttribute('color',new THREE.BufferAttribute(col,3));
const mat=new THREE.PointsMaterial({size:3,sizeAttenuation:false,vertexColors:true});
const pts=new THREE.Points(geo,mat); scene.add(pts);
const pathGeo=new THREE.BufferGeometry(); pathGeo.setAttribute('position',new THREE.BufferAttribute(CAM,3));
const path=new THREE.Line(pathGeo,new THREE.LineBasicMaterial({color:0x33ddff})); scene.add(path);
scene.add(new THREE.AxesHelper(0.1));
const grid=new THREE.GridHelper(4,40,0x333333,0x222222); grid.position.y=ymin; scene.add(grid);
const $=id=>document.getElementById(id);
// points the phone camera never saw got a stand-in height colour (max channel 242) in the app
const fake=new Uint8Array(n); for(let i=0;i<n;i++) fake[i]=Math.max(C[3*i],C[3*i+1],C[3*i+2])==242?1:0;
function recolour(){const m=$('mode').value, src=m=='h'?hCol:camCol, crop=$('crop').checked, r2=$('roi').value**2;
 $('cr').textContent=$('roi').value;
 for(let i=0;i<n;i++){const x=P[3*i],z=P[3*i+2]; const hide=(crop&&(x*x+z*z>r2))||(m=='real'&&fake[i]);
  col[3*i]=hide?0:src[3*i]; col[3*i+1]=hide?0:src[3*i+1]; col[3*i+2]=hide?0:src[3*i+2];}
 geo.attributes.color.needsUpdate=true;}
$('mode').onchange=$('crop').onchange=$('roi').oninput=recolour; recolour();
$('size').oninput=e=>mat.size=+e.target.value; $('path').onchange=e=>path.visible=e.target.checked;
// start looking at the object from the first phone position
// frame the object: 85% of points lie within this distance of the scan centre
const d=new Float32Array(n); for(let i=0;i<n;i++) d[i]=Math.hypot(P[3*i],P[3*i+1],P[3*i+2]);
const r=Math.max(0.05,d.slice().sort()[Math.floor(n*0.85)]);
camera.position.set(r*1.6,r*1.4,r*2.0); ctl.target.set(0,0,0);
const ray=new THREE.Raycaster(); ray.params.Points.threshold=0.01;
renderer.domElement.ondblclick=e=>{const m=new THREE.Vector2(e.clientX/innerWidth*2-1,-e.clientY/innerHeight*2+1);
 ray.setFromCamera(m,camera); const h=ray.intersectObject(pts)[0]; if(h) ctl.target.copy(h.point);};
function resize(){renderer.setSize(innerWidth,innerHeight); camera.aspect=innerWidth/innerHeight; camera.updateProjectionMatrix();}
addEventListener('resize',resize); resize();
renderer.setAnimationLoop(()=>{ctl.update(); renderer.render(scene,camera);});
</script></body></html>
"""


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("scan", nargs="?")
    ap.add_argument("--png", action="store_true", help="also write preview/views.png")
    ap.add_argument("--no-open", action="store_true")
    ap.add_argument("--max-points", type=int, default=400_000)
    ap.add_argument("--ply", default="cloud.ply", help="which cloud in the scan folder, e.g. reprocessed.ply")
    args = ap.parse_args()
    scan = args.scan
    if not scan:
        scans = sorted(glob.glob(os.path.join(ROOT, "scans", "scan_*", args.ply)))
        if not scans:
            raise SystemExit("no scans found - run tools/pull_scans.py first")
        scan = os.path.dirname(scans[-1])
    scan = os.path.abspath(scan)

    P, C = read_ply(os.path.join(scan, args.ply))
    meta = json.load(open(os.path.join(scan, "session.json"))) if os.path.exists(os.path.join(scan, "session.json")) else {}
    cams = np.zeros((0, 3), np.float32)
    if os.path.exists(os.path.join(scan, "transforms.json")):
        t = json.load(open(os.path.join(scan, "transforms.json")))
        cams = np.array([np.array(f["transform_matrix"])[:3, 3] for f in t["frames"]], np.float32).reshape(-1, 3)
    center = np.array(meta.get("center") or np.median(P, 0), np.float32)
    if args.png:
        write_png(scan, P, C, center, cams)
    if len(P) > args.max_points:
        idx = np.random.default_rng(0).choice(len(P), args.max_points, replace=False)
        P, C = P[idx], C[idx]
    P = P - center
    cams = cams - center
    cov = meta.get("coverage", {})
    stats = f"{len(P):,} points · {len(cams)} photos"
    if cov:
        stats += f" · coverage {cov.get('total', 0) * 100:.0f}% (low {cov.get('low', 0) * 100:.0f} / mid {cov.get('mid', 0) * 100:.0f} / high {cov.get('high', 0) * 100:.0f})"
    roi = meta.get("settings", {}).get("roiRadiusM", 1.0)
    html = (HTML.replace("__TITLE__", os.path.basename(scan)).replace("__STATS__", stats)
            .replace("__ROI__", str(min(3.0, roi)))
            .replace("__POS__", base64.b64encode(P.astype("<f4").tobytes()).decode())
            .replace("__COL__", base64.b64encode(C.astype(np.uint8).tobytes()).decode())
            .replace("__CAM__", base64.b64encode(cams.astype("<f4").tobytes()).decode()))
    out = os.path.join(scan, "viewer.html" if args.ply == "cloud.ply" else "viewer_" + os.path.splitext(args.ply)[0] + ".html")
    open(out, "w", encoding="utf-8").write(html)
    print("wrote", out)
    if not args.no_open:
        webbrowser.open("file:///" + out.replace("\\", "/"))


if __name__ == "__main__":
    main()
