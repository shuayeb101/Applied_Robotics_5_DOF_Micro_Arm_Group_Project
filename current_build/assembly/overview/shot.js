const {chromium}=require('playwright');
(async()=>{
 const b=await chromium.launch({args:['--use-gl=angle','--use-angle=swiftshader','--enable-unsafe-swiftshader']});
 const p=await b.newPage({viewport:{width:1900,height:1000}});
 p.on('pageerror',e=>console.log('err',e.message));
 await p.goto('http://localhost:8767/index.html');
 await p.waitForFunction('window.ready===true',null,{timeout:120000});
 await p.screenshot({path:'../D6_overview.png'});
 await b.close();})();
