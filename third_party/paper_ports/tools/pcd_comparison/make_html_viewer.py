#!/usr/bin/env python3
"""Build a self-contained WebGL point viewer from small PCD files.

No external JavaScript/CSS/network resources are required.
"""
import argparse
import json
from pathlib import Path

import numpy as np
import open3d as o3d


def cloud_payload(path, max_points):
    cloud = o3d.io.read_point_cloud(str(path))
    xyz = np.asarray(cloud.points, dtype=np.float32)
    colors = np.asarray(cloud.colors, dtype=np.float32)
    if len(xyz) == 0:
        raise RuntimeError(f"empty PCD: {path}")
    if len(colors) != len(xyz):
        colors = np.full((len(xyz), 3), 0.65, dtype=np.float32)
    finite = np.isfinite(xyz).all(axis=1) & np.isfinite(colors).all(axis=1)
    xyz, colors = xyz[finite], colors[finite]
    if len(xyz) > max_points:
        # Deterministic stratified selection; not used for metrics.
        idx = np.linspace(0, len(xyz) - 1, max_points).astype(np.int64)
        xyz, colors = xyz[idx], colors[idx]
    return {
        "xyz": xyz.reshape(-1).round(5).tolist(),
        "rgb": np.clip(colors * 255.0, 0, 255).astype(np.uint8).reshape(-1).tolist(),
        "count": int(len(xyz)),
        "source": Path(path).name,
    }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--dir", required=True)
    parser.add_argument("--title", required=True)
    parser.add_argument("--out", required=True)
    parser.add_argument("--max-points", type=int, default=70000)
    parser.add_argument("--metrics", default="distance_metrics.json")
    parser.add_argument("--identity", action="store_true")
    args = parser.parse_args()
    folder = Path(args.dir)
    metrics_path = folder / args.metrics
    metrics = json.loads(metrics_path.read_text()) if metrics_path.exists() else {}
    identity_note = ""
    if args.identity:
        identical = all(v.get("byte_identical") for v in metrics.get("runs", {}).values())
        identity_note = ("<h2>文件一致性</h2><div class='muted'>map.pcd 与 map_ori.pcd 的 original/port "
                         "SHA-256 均完全相同，XYZ 逐点相同；因此没有非零距离热图。"
                         "下方为 0.10 m 体素可视化副本，完整地图约 733 万点。</div>" if identical else
                         "<h2>文件一致性</h2><div class='muted'>存在不同的地图，请查看指标 JSON。</div>")

    datasets = {
        "original": ("原版地图（原始颜色）", folder / "original_map.pcd"),
        "off": ("port_off → 原版距离", folder / "port_off_to_original_distance.pcd"),
        "aug": ("port_aug → 原版距离", folder / "port_aug_to_original_distance.pcd"),
        "off_overlay": ("off 叠加：原版红 / 改版青", folder / "port_off_overlay_original_red_variant_cyan.pcd"),
        "aug_overlay": ("aug 叠加：原版红 / 改版青", folder / "port_aug_overlay_original_red_variant_cyan.pcd"),
    }
    known = {path.name: (key, label) for key, (label, path) in datasets.items()}
    for path in sorted(folder.glob("*.pcd")):
        if path.name not in known:
            datasets[path.stem] = (path.stem, path)
    payload = {}
    for key, (_, path) in datasets.items():
        if path.exists():
            payload[key] = cloud_payload(path, args.max_points)

    labels = {key: label for key, (label, _) in datasets.items() if key in payload}
    html = r'''<!doctype html>
<html lang="zh-CN"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>__TITLE__</title>
<style>
html,body{margin:0;height:100%;overflow:hidden;background:#10141b;color:#e8edf5;font:14px/1.5 system-ui,"Microsoft YaHei",sans-serif}
#view{position:absolute;inset:0;cursor:grab}#view:active{cursor:grabbing}
#panel{position:absolute;left:14px;top:14px;width:310px;max-height:calc(100% - 28px);overflow:auto;background:rgba(17,23,32,.92);border:1px solid #344054;border-radius:10px;padding:14px;box-shadow:0 8px 30px #0008}
h1{font-size:16px;margin:0 0 8px}h2{font-size:13px;margin:16px 0 6px;color:#9fc5ff}
select,input[type=range]{width:100%}select{background:#1d2634;color:#fff;border:1px solid #475467;border-radius:6px;padding:7px}
button{background:#24344a;color:#e8edf5;border:1px solid #475467;border-radius:6px;padding:6px 9px;margin:3px 4px 3px 0;cursor:pointer}
button:hover{background:#314765}.row{margin:9px 0}.muted{color:#aab6c8;font-size:12px}.metric{display:grid;grid-template-columns:1fr auto;gap:3px 12px;font-size:12px}
.metric b{font-variant-numeric:tabular-nums}.legend{height:12px;border-radius:4px;background:linear-gradient(90deg,#30123b,#4662d9,#1fb7c9,#35d66b,#b5dd2b,#fbb82a,#f5761c,#d93806,#7a0403)}
#hint{position:absolute;right:14px;bottom:12px;background:#111720cc;padding:8px 11px;border-radius:7px;color:#b8c4d6;font-size:12px}
</style></head><body>
<canvas id="view"></canvas>
<button id="togglePanel" style="position:absolute;left:14px;top:14px;z-index:3">隐藏面板</button>
<div id="panel" style="top:52px"><h1>__TITLE__</h1>
<div class="muted">原始世界坐标，未做 ICP / SE3 / 尺度对齐。距离色仅用于观察几何差异，不是 ATE 或精度排名。</div>
<div class="row"><select id="mode"></select></div>
<div class="row"><label>点大小 <span id="sizeLabel">1.8</span></label><input id="size" type="range" min="0.4" max="5" step="0.1" value="1.8"></div>
<div><button id="reset">重置视角</button><button id="top">俯视 XY</button><button id="side">侧视 XZ</button></div>
<div><button id="save">保存当前截图</button></div>
<div id="count" class="muted"></div>
__IDENTITY_NOTE__<h2>距离统计（点到对面最近邻）</h2><div id="metrics" class="metric"></div>
<h2>颜色标尺</h2><div class="legend"></div><div class="muted">0 m → __VMAX__ m（超出按最高色；统计不截断）</div>
<div class="muted" id="source"></div></div>
<div id="hint">左键旋转 · 右键/Shift+左键平移 · 滚轮缩放</div>
<script>
const DATA=__DATA__, LABELS=__LABELS__, METRICS=__METRICS__;
const canvas=document.getElementById('view'), gl=canvas.getContext('webgl',{preserveDrawingBuffer:true,antialias:true});
if(!gl){document.body.innerHTML='<p style="padding:30px">浏览器不支持 WebGL。请使用 Chrome/Edge 打开，或直接用 CloudCompare 打开 PCD。</p>';throw Error('no webgl')}
const vs=`attribute vec3 p;attribute vec3 c;uniform mat4 mvp;uniform float ps;varying vec3 vc;void main(){gl_Position=mvp*vec4(p,1.0);gl_PointSize=ps;vc=c;}`;
const fs=`precision mediump float;varying vec3 vc;void main(){vec2 q=gl_PointCoord-0.5;if(dot(q,q)>0.25)discard;gl_FragColor=vec4(vc,1.0);}`;
function shader(type,src){const s=gl.createShader(type);gl.shaderSource(s,src);gl.compileShader(s);if(!gl.getShaderParameter(s,gl.COMPILE_STATUS))throw Error(gl.getShaderInfoLog(s));return s}
const prog=gl.createProgram();gl.attachShader(prog,shader(gl.VERTEX_SHADER,vs));gl.attachShader(prog,shader(gl.FRAGMENT_SHADER,fs));gl.linkProgram(prog);gl.useProgram(prog);
const locP=gl.getAttribLocation(prog,'p'),locC=gl.getAttribLocation(prog,'c'),locMVP=gl.getUniformLocation(prog,'mvp'),locPS=gl.getUniformLocation(prog,'ps');
let buffers={};for(const k in DATA){const d=DATA[k];const pb=gl.createBuffer();gl.bindBuffer(gl.ARRAY_BUFFER,pb);gl.bufferData(gl.ARRAY_BUFFER,new Float32Array(d.xyz),gl.STATIC_DRAW);const cb=gl.createBuffer();gl.bindBuffer(gl.ARRAY_BUFFER,cb);gl.bufferData(gl.ARRAY_BUFFER,new Uint8Array(d.rgb),gl.STATIC_DRAW);buffers[k]={pb,cb,count:d.xyz.length/3}}
function mat4(){return new Float32Array(16)}
function identity(){const m=mat4();m[0]=m[5]=m[10]=m[15]=1;return m}
function multiply(a,b){const o=mat4();for(let c=0;c<4;c++)for(let r=0;r<4;r++){o[c*4+r]=a[r]*b[c*4]+a[4+r]*b[c*4+1]+a[8+r]*b[c*4+2]+a[12+r]*b[c*4+3]}return o}
function perspective(fovy,aspect,near,far){const f=1/Math.tan(fovy/2),m=mat4();m[0]=f/aspect;m[5]=f;m[10]=(far+near)/(near-far);m[11]=-1;m[14]=2*far*near/(near-far);return m}
function lookAt(eye,center,up){let zx=eye[0]-center[0],zy=eye[1]-center[1],zz=eye[2]-center[2];let zl=Math.hypot(zx,zy,zz);zx/=zl;zy/=zl;zz/=zl;let xx=zy*up[2]-zz*up[1],xy=zz*up[0]-zx*up[2],xz=zx*up[1]-zy*up[0],xl=Math.hypot(xx,xy,xz);xx/=xl;xy/=xl;xz/=xl;const yx=zy*xz-zz*xy,yy=zz*xx-zx*xz,yz=zx*xy-zy*xx;const m=identity();m[0]=xx;m[4]=xy;m[8]=xz;m[1]=yx;m[5]=yy;m[9]=yz;m[2]=zx;m[6]=zy;m[10]=zz;m[12]=-(xx*eye[0]+xy*eye[1]+xz*eye[2]);m[13]=-(yx*eye[0]+yy*eye[1]+yz*eye[2]);m[14]=-(zx*eye[0]+zy*eye[1]+zz*eye[2]);return m}
const all=[].concat(...Object.values(DATA).map(d=>{const a=[];for(let i=0;i<d.xyz.length;i+=3)a.push([d.xyz[i],d.xyz[i+1],d.xyz[i+2]]);return a}));
let min=[Infinity,Infinity,Infinity],max=[-Infinity,-Infinity,-Infinity];for(const p of all)for(let i=0;i<3;i++){min[i]=Math.min(min[i],p[i]);max[i]=Math.max(max[i],p[i])}
const center=min.map((v,i)=>(v+max[i])/2),span=Math.max(...max.map((v,i)=>v-min[i]),1);
function fitDistance(){const aspect=canvas.width/Math.max(1,canvas.height);return span*1.35*Math.max(1,1/aspect)}
let yaw=-1.05,pitch=-0.62,distance=fitDistance(),pan=[0,0,0],mode=Object.keys(DATA)[0],pointSize=1.8;
function resize(){const dpr=Math.min(devicePixelRatio||1,2);const w=Math.floor(innerWidth*dpr),h=Math.floor(innerHeight*dpr);if(canvas.width!==w||canvas.height!==h){canvas.width=w;canvas.height=h;gl.viewport(0,0,w,h)}}
function camera(){const cp=Math.cos(pitch),eye=[center[0]+pan[0]+distance*cp*Math.sin(yaw),center[1]+pan[1]+distance*cp*Math.cos(yaw),center[2]+pan[2]+distance*Math.sin(pitch)];return multiply(perspective(50*Math.PI/180,canvas.width/canvas.height,Math.max(0.01,distance/1000),distance*20),lookAt(eye,[center[0]+pan[0],center[1]+pan[1],center[2]+pan[2]],[0,0,1]))}
function draw(){resize();gl.clearColor(.063,.078,.106,1);gl.clear(gl.COLOR_BUFFER_BIT|gl.DEPTH_BUFFER_BIT);gl.enable(gl.DEPTH_TEST);const mvp=camera();gl.uniformMatrix4fv(locMVP,false,mvp);gl.uniform1f(locPS,pointSize*(devicePixelRatio||1));const b=buffers[mode];gl.bindBuffer(gl.ARRAY_BUFFER,b.pb);gl.enableVertexAttribArray(locP);gl.vertexAttribPointer(locP,3,gl.FLOAT,false,0,0);gl.bindBuffer(gl.ARRAY_BUFFER,b.cb);gl.enableVertexAttribArray(locC);gl.vertexAttribPointer(locC,3,gl.UNSIGNED_BYTE,true,0,0);gl.drawArrays(gl.POINTS,0,b.count);requestAnimationFrame(draw)}
const sel=document.getElementById('mode');for(const k in LABELS){const o=document.createElement('option');o.value=k;o.textContent=LABELS[k];sel.appendChild(o)}sel.value=mode;sel.onchange=()=>{mode=sel.value;document.getElementById('count').textContent=DATA[mode].count.toLocaleString()+' 个显示点（指标使用完整点云）';document.getElementById('source').textContent=DATA[mode].source};
document.getElementById('size').oninput=e=>{pointSize=+e.target.value;document.getElementById('sizeLabel').textContent=pointSize.toFixed(1)};
function reset(){yaw=-1.05;pitch=-0.62;distance=fitDistance();pan=[0,0,0]}document.getElementById('reset').onclick=reset;
document.getElementById('top').onclick=()=>{yaw=0;pitch=-1.45;distance=fitDistance();pan=[0,0,0]};
document.getElementById('togglePanel').onclick=()=>{const p=document.getElementById('panel');const hidden=p.style.display==='none';p.style.display=hidden?'block':'none';document.getElementById('togglePanel').textContent=hidden?'隐藏面板':'显示面板'};
document.getElementById('side').onclick=()=>{yaw=0;pitch=0;distance=span*1.1;pan=[0,0,0]};
document.getElementById('save').onclick=()=>{const a=document.createElement('a');a.download='pcd_view_'+mode+'.png';a.href=canvas.toDataURL('image/png');a.click()};
let dragging=false,button=0,lastX=0,lastY=0;canvas.addEventListener('contextmenu',e=>e.preventDefault());canvas.addEventListener('mousedown',e=>{dragging=true;button=e.button;lastX=e.clientX;lastY=e.clientY});addEventListener('mouseup',()=>dragging=false);addEventListener('mousemove',e=>{if(!dragging)return;const dx=e.clientX-lastX,dy=e.clientY-lastY;lastX=e.clientX;lastY=e.clientY;if(button===0&&!e.shiftKey){yaw-=dx*.006;pitch=Math.max(-1.55,Math.min(1.55,pitch-dy*.006))}else{const s=distance*.0015;pan[0]-=dx*s*Math.cos(yaw);pan[1]+=dx*s*Math.sin(yaw);pan[2]+=dy*s}});canvas.addEventListener('wheel',e=>{e.preventDefault();distance=Math.max(span*.015,Math.min(span*15,distance*Math.exp(e.deltaY*.001)))},{passive:false});
const metricDiv=document.getElementById('metrics');for(const v in METRICS.pairs){const p=METRICS.pairs[v];for(const dir of ['variant_to_original','original_to_variant']){const s=p[dir];const title=document.createElement('div');title.style.cssText='grid-column:1/3;color:#9fc5ff;margin-top:7px';title.textContent=v+' / '+(dir==='variant_to_original'?'改版→原版':'原版→改版');metricDiv.appendChild(title);for(const [name,key] of [['平均','mean_m'],['中位','median_m'],['P95','p95_m'],['最大','max_m']]){const a=document.createElement('span'),b=document.createElement('b');a.textContent=name;b.textContent=(s[key]*100).toFixed(2)+' cm';metricDiv.append(a,b)}}}
if(!METRICS.pairs)metricDiv.textContent='本目录未提供统计。';
sel.onchange();reset();draw();
</script></body></html>'''
    vmax = metrics.get("display_color_scale_m", [0, 0.1])[1]
    html = (html.replace("__TITLE__", args.title)
                .replace("__DATA__", json.dumps(payload, separators=(",", ":")))
                .replace("__LABELS__", json.dumps(labels, ensure_ascii=False))
                .replace("__METRICS__", json.dumps(metrics, separators=(",", ":")))
                .replace("__IDENTITY_NOTE__", identity_note)
                .replace("__VMAX__", f"{vmax:.3g}"))
    Path(args.out).write_text(html, encoding="utf-8")
    print(f"WROTE {args.out} ({Path(args.out).stat().st_size / 1e6:.2f} MB)")


if __name__ == "__main__":
    main()
