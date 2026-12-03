import numpy as np, json, base64, sys, subprocess
S='/tmp/claude-0/-home-user-Robotic-arm/36d971c5-702d-526f-a839-2aa892e619d1/scratchpad/'
d=np.load(S+'trajB/mesh.npz'); V=d['V'].astype(np.float32); F=d['F'].astype(np.uint32)
cfg=json.load(open(sys.argv[1]))
reg=np.zeros(len(F),bool)
if 'region' in cfg: reg[np.array(json.load(open(cfg['region'])),int)]=True
lines=cfg.get('lines',[])
data={'v':base64.b64encode(V.tobytes()).decode(),'f':base64.b64encode(F.tobytes()).decode(),'reg':base64.b64encode(reg.astype(np.uint8).tobytes()).decode(),'lines':lines,'views':cfg['views'],'title':cfg.get('title',''),'legend':cfg.get('legend',[])}
html=r'''<!doctype html><html><head><meta charset="utf-8"><style>html,body{margin:0;background:#fafafa;font-family:'WenQuanYi Zen Hei',sans-serif}#c{width:1500px;height:1100px;display:block}
#t{position:absolute;left:40px;top:22px;font-size:34px;font-weight:bold;color:#1d2f3a}#lg{position:absolute;left:20px;top:78px;font-size:20px;color:#333}#lg span{display:inline-block;margin-left:26px}
.vt{position:absolute;font-size:20px;color:#555}</style></head><body><canvas id="c" width="1500" height="1100"></canvas><div id="t"></div><div id="lg"></div><script>/*THREE*/</script><script>
const D=/*DATA*/;function b64(s,T){const b=atob(s);const u=new Uint8Array(b.length);for(let i=0;i<b.length;i++)u[i]=b.charCodeAt(i);return new T(u.buffer)}
const W=1500,H=1100;const R=new THREE.WebGLRenderer({canvas:document.getElementById('c'),antialias:true,preserveDrawingBuffer:true});R.setPixelRatio(window.devicePixelRatio);R.setSize(W,H,false);R.setClearColor(0xfafafa);R.autoClear=false;
const V=b64(D.v,Float32Array),F=b64(D.f,Uint32Array),G=b64(D.reg,Uint8Array);
// 非索引网格，按面着色
const pos=new Float32Array(F.length*3),col=new Float32Array(F.length*3);const c0=new THREE.Color(0xd5d9dc),c1=new THREE.Color(0xf2c9a0);
for(let t=0;t<F.length/3;t++){const c=G[t]?c1:c0;for(let k=0;k<3;k++){const i=F[t*3+k];pos.set([V[i*3],V[i*3+1],V[i*3+2]],(t*3+k)*3);col.set([c.r,c.g,c.b],(t*3+k)*3)}}
const g=new THREE.BufferGeometry();g.setAttribute('position',new THREE.BufferAttribute(pos,3));g.setAttribute('color',new THREE.BufferAttribute(col,3));g.computeVertexNormals();
g.computeBoundingBox();const ctr=g.boundingBox.getCenter(new THREE.Vector3());
const sc=new THREE.Scene();sc.add(new THREE.Mesh(g,new THREE.MeshLambertMaterial({vertexColors:true,side:THREE.DoubleSide,polygonOffset:true,polygonOffsetFactor:2,polygonOffsetUnits:2})));
sc.add(new THREE.AmbientLight(0xffffff,0.55));const L1=new THREE.DirectionalLight(0xffffff,0.55);sc.add(L1);
D.lines.forEach(ls=>{if(ls.pl){ls.pl.forEach(L=>{if(L.length<2)return;const pts=L.filter((p,i)=>i%2==0||i==L.length-1).map(p=>new THREE.Vector3(...p));const cv=new THREE.CatmullRomCurve3(pts);const tg=new THREE.TubeGeometry(cv,Math.max(8,pts.length*2),ls.w||0.6,6,false);sc.add(new THREE.Mesh(tg,new THREE.MeshBasicMaterial({color:ls.c})))});if(ls.pts){ls.pts.forEach(p=>{const s=new THREE.Mesh(new THREE.SphereGeometry(ls.r||1.4,12,8),new THREE.MeshBasicMaterial({color:ls.pc||ls.c}));s.position.set(...p);sc.add(s)})}return}const arr=new Float32Array(ls.p.flat(2));const lg=new THREE.BufferGeometry();lg.setAttribute('position',new THREE.BufferAttribute(arr,3));
 const m=ls.dash?new THREE.LineDashedMaterial({color:ls.c,dashSize:2,gapSize:1.5,depthTest:true}):new THREE.LineBasicMaterial({color:ls.c,depthTest:true});const L=new THREE.LineSegments(lg,m);if(ls.dash)L.computeLineDistances();sc.add(L);
 if(ls.pts){ls.pts.forEach(p=>{const s=new THREE.Mesh(new THREE.SphereGeometry(ls.r||1.4,12,8),new THREE.MeshBasicMaterial({color:ls.pc||ls.c}));s.position.set(...p);sc.add(s)})}});
document.getElementById('t').textContent=D.title;document.getElementById('lg').innerHTML=D.legend.map(l=>`<span><b style="color:${l[0]}">${l[2]||'━'}</b> ${l[1]}</span>`).join('');
R.clear();D.views.forEach(v=>{const cam=new THREE.OrthographicCamera(-1,1,1,-1,-3000,3000);const d=new THREE.Vector3(...v.dir).normalize();const t=new THREE.Vector3(...(v.target||[ctr.x,ctr.y,ctr.z]));
 cam.position.copy(t).addScaledVector(d,1000);cam.up.set(0,0,1);cam.lookAt(t);const h=v.half,a=v.w/v.h;cam.left=-h*a;cam.right=h*a;cam.top=h;cam.bottom=-h;cam.updateProjectionMatrix();
 L1.position.copy(cam.position).add(new THREE.Vector3(0,0,500));R.setViewport(v.x,H-v.y-v.h,v.w,v.h);R.setScissor(v.x,H-v.y-v.h,v.w,v.h);R.setScissorTest(true);R.render(sc,cam);
 if(v.label){const e=document.createElement('div');e.className='vt';e.style.left=(v.x+10)+'px';e.style.top=(v.y-4)+'px';e.textContent=v.label;document.body.appendChild(e)}});
window.READY=true;</script></body></html>'''
html=html.replace('/*THREE*/',open(S+'three/package/build/three.min.js').read()).replace('/*DATA*/',json.dumps(data))
open(S+'trajB/page.html','w').write(html)
js=f"""const {{chromium}}=require('playwright');(async()=>{{const b=await chromium.launch({{args:['--use-gl=swiftshader','--enable-unsafe-swiftshader']}});const p=await b.newPage({{viewport:{{width:1500,height:1100}},deviceScaleFactor:{cfg.get('scale',1)}}});
await p.goto('file://{S}trajB/page.html');await p.waitForFunction('window.READY');await p.screenshot({{path:'{sys.argv[2]}'}});await b.close()}})()"""
open(S+'trajB/r.js','w').write(js); subprocess.run(['node',S+'trajB/r.js'],check=True)
