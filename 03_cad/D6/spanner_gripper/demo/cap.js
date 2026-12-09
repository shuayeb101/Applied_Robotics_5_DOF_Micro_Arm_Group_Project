const {chromium}=require('playwright');
(async()=>{
 const b=await chromium.launch({args:['--use-gl=angle','--use-angle=swiftshader','--enable-unsafe-swiftshader']});
 const p=await b.newPage({viewport:{width:1280,height:720}});
 p.on('console',m=>console.log('console',m.text())); p.on('pageerror',e=>console.log('err',e.message));
 await p.goto('http://localhost:8766/index.html');
 await p.waitForFunction('window.ready===true',null,{timeout:120000});
 const N=await p.evaluate('window.N'); const only=process.argv[2]?process.argv[2].split(',').map(Number):[...Array(N).keys()];
 for(const i of only){await p.evaluate(i=>window.show(i),i); await p.screenshot({path:`shots/${String(i).padStart(4,'0')}.png`});}
 await b.close();})();
