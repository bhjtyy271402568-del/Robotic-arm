import json,sys,subprocess,os
S='/tmp/claude-0/-home-user-Robotic-arm/36d971c5-702d-526f-a839-2aa892e619d1/scratchpad/pres'
views=json.load(open(sys.argv[1])); out=sys.argv[2]; scale=float(sys.argv[3]) if len(sys.argv)>3 else 1
html=open(os.environ.get('TPL',S+'/tpl.html')).read().replace('/*THREE*/',open(S+'/../three/package/build/three.min.js').read()).replace('/*DATA*/',open(sys.argv[4] if len(sys.argv)>4 else S+'/data.json').read())
open(S+'/page.html','w').write(html)
js=f"""const {{chromium}}=require('playwright');(async()=>{{const b=await chromium.launch({{args:['--use-gl=swiftshader','--enable-unsafe-swiftshader','--ignore-gpu-blocklist']}});
const p=await b.newPage({{viewport:{{width:1600,height:1000}},deviceScaleFactor:{scale}}});p.on('console',m=>console.log('C:',m.text()));
await p.goto('file://{S}/page.html');await p.waitForFunction('window.READY',{{timeout:120000}});
const V={json.dumps(views,ensure_ascii=False)};
for(const k in V){{await p.evaluate(o=>view(o),V[k]);await p.screenshot({{path:'{out}_'+k+'.png'}});console.log('ok',k)}}
await b.close()}})()"""
open(S+'/r.js','w').write(js); subprocess.run(['node',S+'/r.js'],check=True,timeout=1200)
