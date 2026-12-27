// 검증할 화면, 결과 경로 접두어, run_module.jl의 폴더, 브라우저 종류와 선택적인 과도 결과 폴더를 받는다.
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
 if(await page.locator('#showTime').isVisible()){
   const get=id=>page.locator('#'+id);
   const read=async id=>(await get(id).innerText()).replace(/\s+/g,' ').trim();
   await get('deg').click();
   const steadyPeak=await read('peak');
   const spacing=await get('spacing').inputValue();
   const snapshot=await get('current').inputValue();
   await get('showTime').click();
   await get('deg').click();
   assert.ok((await read('peak')).includes('25.00'));
   assert.ok((await read('nodesText')).includes('2 mm'));
   assert.equal(await get('experiment').isVisible(),false);
   assert.equal(await get('spacing').isVisible(),false);
   assert.equal(await get('adjust').isVisible(),false);
   await get('timeStep').press('ArrowRight');
   assert.equal(await read('timeNow'),'1.25 초');
   await get('timeStep').press('ArrowRight');
   assert.equal(await read('timeNow'),'5 초');
   await get('timeStep').press('Home');
   await get('timeSpeed').selectOption('60');
   await get('timePlay').click();
   await page.waitForFunction(()=>Number(document.querySelector('#timeStep').value)>5,null,{timeout:8000});
   await get('timePlay').click();
   const paused=await read('timeNow');
   await page.waitForTimeout(240);
   assert.equal(await read('timeNow'),paused);
   await get('timeStep').fill('120');
   assert.equal(await read('curveCurrent'),'12 A');
   assert.ok((await read('powerTotal')).includes('4.896'));
   await get('timePeak').click();
   assert.equal(await read('timeNow'),'286.25 초');
   assert.equal(await read('curveCurrent'),'2.75 A');
   assert.ok((await read('peak')).includes('31.26'));
   assert.ok((await read('warmTag')).includes('C03'));
   assert.equal((await metric()).w,width);
   await get('kel').click();
   assert.ok((await read('peak')).includes('304.41'));
   await get('deg').click();
   await get('cell2').click();
   await get('level').fill('12');
   await page.screenshot({path:process.argv[3]+width+'-time.png',fullPage:true});
   if (width===1366||width===390){
     for(const id of ['nativeFile','casefile','timeCsv','csv']){
        const [file]=await Promise.all([page.waitForEvent('download',{timeout:10000}),get(id).click()]);
        const body=fs.readFileSync(await file.path(),'utf8');
        const expected={nativeFile:'drive4.toml',casefile:'case.toml',timeCsv:'history.csv',csv:'nuri-286.25s.csv'}[id];
        assert.equal(file.suggestedFilename(),expected);
        if(id==='csv'){
           const lines=body.trim().split('\n');
           assert.equal(lines.length,1+5*9*9*13);
           if(process.argv[6]){
              const reference=fs.readFileSync(path.join(process.argv[6],'field.csv'),'utf8').trim().split(/\r?\n/);
              const column=reference[0].split(',').indexOf('286.25');
              assert.ok(column>=4);
              for(let i=1;i<lines.length;i++){
                 const line=lines[i].split(','),raw=reference[i].split(',');
                 assert.equal(line[0],raw[0]);
                 for(let axis=1;axis<4;axis++)assert.ok(Math.abs(Number(line[axis])-Number(raw[axis]))<1e-10);
                 assert.equal(Number(line[4]),Number(raw[column]));
              }
           }
        }else if(process.argv[6]){
           const loc=id==='nativeFile'?path.join(__dirname,expected):path.join(process.argv[6],expected);
           assert.equal(body,fs.readFileSync(loc,'utf8').replace(/\r\n/g,'\n'));
        }
     }
   }
   await get('timeEnd').click();
   assert.equal(await read('timeNow'),'600 초');
   assert.equal(await read('curveCurrent'),'0 A');
   assert.ok((await read('powerTotal')).includes('0.000'));
   assert.ok((await read('peak')).includes('30.09'));
   assert.ok((await read('warmTag')).includes('C03'));
   assert.equal(await read('inputEnergy'),'1077.80 J');
   assert.equal(await read('storedEnergy'),'661.63 J');
   assert.equal(await read('coolingEnergy'),'416.17 J');
   assert.equal((await metric()).w,width);
   await get('timePlay').click();
   await page.waitForFunction(()=>Number(document.querySelector('#timeStep').value)<590);
   await get('showScene').click();
   assert.equal(await get('timeline').isVisible(),false);
   assert.equal(await get('spacing').inputValue(),spacing);
   assert.equal(await get('current').inputValue(),snapshot);
   assert.equal(await read('peak'),steadyPeak);
   assert.equal(await get('timePlay').getAttribute('aria-controls'),'timeStep');
   console.log('time',width,'OK');
 }
 assert.deepEqual(errors,[]);
 await page.close();
 }
}finally{await web.close()}
})().catch(e=>{console.error(e);process.exitCode=1})
