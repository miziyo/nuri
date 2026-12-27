// 검증할 화면, 결과 경로 접두어, run_module.jl의 폴더, 브라우저 종류를 받는다.
const playwright = require(process.env.PWPKG || 'playwright');
const engine = process.argv[5] || 'chromium';
if (!['chromium', 'firefox'].includes(engine)) throw Error("chromium 또는 firefox를 지정하세요.");
const {pathToFileURL}=require('url'),fs=require('fs'),path=require('path'),assert=require('node:assert/strict');
(async()=>{
const web=await playwright[engine].launch({headless:true});
try {
 for(const width of [1366,390,768,1024,320,900,1536]){
 const page=await web.newPage({viewport:{width,height:width===1366?768:(width>1000?910:844)}, deviceScaleFactor:width===390?1.5:1,acceptDownloads:true});
 const errors=[];
 page.on('pageerror',e=>errors.push(e.message));
 page.on('request',r=>{if(!r.url().startsWith("file:")&&!r.url().startsWith("blob:"))errors.push("network")});
 await page.goto(pathToFileURL(path.resolve(process.argv[2])).href);
 await page.waitForFunction(()=>document.getElementById("cell2")?.getAttribute('aria-pressed')==='true',{},{timeout:12000}).catch(()=>{throw Error(JSON.stringify(errors))});
 await page.evaluate(()=>document.fonts.ready);
 const metric=()=>page.evaluate(()=>({w:document.documentElement.scrollWidth,h:document.documentElement.scrollHeight,canvas:document.querySelector('#view').width,peak:document.querySelector('#peak').innerText}));
 const current=await metric();
 console.log(width,current);
 await page.screenshot({path:process.argv[3]+width+'.png',fullPage:true});
 assert.ok(current.peak.includes('61.11'));
 await page.locator('#adjust').click();
 await page.locator('#current').fill('0');
 await page.waitForFunction(()=>document.querySelector('#peak').innerText.includes('25.00'),{},{timeout:3000});
 assert.ok((await page.locator('#powerTotal').innerText()).includes('0.000'));
 await page.locator('#current').fill('8');
 await page.locator('#res0').fill('16');
 await page.waitForFunction(()=>document.querySelector('#warmTag').innerText.includes('C01'),{},{timeout:3000});
 assert.ok((await page.locator('#powerTotal').innerText()).includes('2.816'));
 assert.equal((await metric()).w,width);
 if(width===1366||width===390)await page.screenshot({path:process.argv[3]+width+'-edit.png',fullPage:true});
 if(width===1366){
   for(const id of ['nativeFile','casefile','csv']){
     const [d]=await Promise.all([page.waitForEvent('download',{timeout:10000}),page.locator('#'+id).click()]);
     fs.copyFileSync(await d.path(),process.argv[3]+id+'-trial.'+(id==='csv'?'csv':'toml'));
   }
 }
 await page.locator('#showProof').click();
 assert.ok((await page.locator('#powerTotal').innerText()).includes('4.896'));
 await page.locator('#back').click();
 assert.ok((await page.locator('#powerTotal').innerText()).includes('2.816'));
 await page.locator('#trialReset').click();
 await page.locator('#adjust').click();
 await page.locator('#cell0').click();
 assert.match(await page.locator('#activeCell').innerText(),/C01/);
 await page.locator('#level').fill('6');
 assert.equal(await page.locator('#readValue').innerText(),'40.93 °C');
 await page.locator('#overhead').click();
 const box=await page.locator('#view').boundingBox();
 const nextxy=await page.evaluate(()=>{let box=document.querySelector('#view').getBoundingClientRect();let ratio=Math.min((box.width-(box.width<500?75:113))/64,(box.height-42)/64);return [box.width/2+(box.width<500?14:9)+16*ratio,box.height/2-7+16*ratio]});
 await page.mouse.click(box.x+nextxy[0],box.y+nextxy[1]);
 assert.match(await page.locator('#activeCell').innerText(),/C02/);
 await page.locator('#wire').click();
 await page.locator('#palette').selectOption('1');
 await page.locator('#kel').click();
 await page.locator('#spacing').selectOption('2');
 assert.equal(await page.locator('#nodes').innerText(),'22,345');
 await page.locator('#reset').click();
 await page.locator('#view').press('ArrowLeft');
 for (const id of ['casefile','csv','nativeFile']){
   const [d]=await Promise.all([page.waitForEvent('download',{timeout:10000}),page.locator('#'+id).click()]);
   const text=fs.readFileSync(await d.path(),'utf8');
   if(id==='csv')assert.equal(text.trim().split('\n').length,5266);
   else if(id==='nativeFile') assert.equal(text,fs.readFileSync('series4.toml','utf8'));
   else assert.equal(text,fs.readFileSync(path.join(process.argv[4] || 'osheat3','h0.002','case.toml'),'utf8'));
 }
 await page.locator('#showChannel').click();
 assert.equal((await metric()).w,width);
 assert.ok((await page.locator('#chCell2').innerText()).includes('96.43'));
 await page.locator('#chIdle').click();
 assert.equal(await page.locator('#chHeat').innerText(),'0.000 W');
 await page.locator('#chHalf').click();
 assert.equal(await page.locator('#chHeat').innerText(),'1.224 W');
 await page.locator('#chFine').click();
 assert.ok((await page.locator('#chCell2').innerText()).includes('96.44'));
 await page.locator('#chFast').click();
 assert.equal(await page.locator('#chOut').innerText(),'25.74 °C');
 assert.ok((await page.locator('#chCell2').innerText()).includes('94.54'));
 await page.screenshot({path:process.argv[3]+width+'-channel.png',fullPage:true});
 for (const id of ['chCSV','casefile','chLayout','nativeFile']){
   const [d]=await Promise.all([page.waitForEvent('download',{timeout:10000}),page.locator('#'+id).click()]);
   const text=fs.readFileSync(await d.path(),'utf8');
   if(id==='chCSV')assert.equal(text.trim().split('\n').length,6);
   else if(id==='nativeFile')assert.equal(text,fs.readFileSync('series4.toml','utf8'));
   else assert.equal(text,fs.readFileSync('channel_layout.toml','utf8').replace('inlet_speed_m_s = 0.01','inlet_speed_m_s = 0.02'));
 }
 if(width===1366){
   for(const [button,current,step] of [['chIdle','0.0','0.002'],['chHalf','-6.0','0.002'],['chBase','-12.0','0.002'],['chFine','-12.0','0.001']]){
     await page.locator('#'+button).click();
     for (const id of ['nativeFile','casefile']){
       const [d]=await Promise.all([page.waitForEvent('download',{timeout:10000}),page.locator('#'+id).click()]);
       const text=fs.readFileSync(await d.path(),'utf8');
       assert.ok(text.includes(id==='nativeFile'?'i0 = '+current+'\n':'solid_spacing_m = '+step+'\n'));
       if(button==='chFine')fs.copyFileSync(await d.path(),process.argv[3]+id+'-fine.toml');
     }
   }
 }
 await page.locator('#showProof').click();
 const m=await metric();
 await page.screenshot({path:process.argv[3]+width+'-evidence.png',fullPage:true});
 assert.equal(m.w,width);
 assert.equal(current.w,width);
 assert.equal(await page.locator('#meshes tbody tr').count(),4);
 assert.equal(await page.locator('#batch tbody tr').count(),3);
 await page.locator('#back').click();
 assert.equal(await page.locator('#scene').isVisible(),true);
 assert.deepEqual(errors,[]);
 await page.close();
 }
}finally{await web.close()}
})().catch(e=>{console.error(e);process.exitCode=1})
