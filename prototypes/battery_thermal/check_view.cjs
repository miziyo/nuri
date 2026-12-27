// 브라우저에서 실제 계산 폴더와 기록·표본·파일 내보내기를 대조한다.
const assert=require('node:assert/strict'),fs=require('node:fs'),path=require('node:path');
const {pathToFileURL}=require('node:url');
const playwright=require(process.env.PWPKG||'playwright');
const [file,out,dir,engine]=process.argv.slice(2);
const raw=p=>fs.readFileSync(path.join(dir,p));
const rows=b=>b.toString('utf8').trim().split(/\r?\n/).map(line=>line.split(','));
const [names,...data]=rows(raw('history.csv'));
const firstCell=names[8].replace(/_center_K$/,'');
assert.ok(firstCell.length>0 && firstCell!==names[8]);
const last=data.length-1;
const cells=(names.length-8)/5-1;
const max=Math.max(...data.map(r=>+r[7]));
const peak=data.findIndex(r=>+r[7]===max);
const atPeak=Array.from({length:cells+1},(_,i)=>i).find(i=>+data[peak][9+i*5]===max);
const [fieldNames,...field]=rows(raw('field.csv'));
const getNumber=async(p,id)=> Number((await p.locator('#'+id).innerText()).replace(/,/g,'').trim().split(/[ °A-Z]/)[0]);
const verify=async(p,id,v,atol=0.00501)=>{const value=await getNumber(p,id);assert.ok(Math.abs(value-v)<atol,[id,value,v].join(' '))};
(async()=>{
 const browser=await playwright[engine].launch({headless:true});
 try{
  const issues=[];
  for(const width of [1366,390,320,640,767,820,821,1010,1440]){
   const p=await browser.newPage({viewport:{width,height:width===1366?844:880},acceptDownloads:true,colorScheme:[390,821,1440].includes(width)?'dark':'light'});
   p.on('pageerror',error=>issues.push(error.message));
   p.on('console',message=>{if(message.type()==='error')issues.push(message.text().slice(0,160))});
   p.on('request',r=>{if(!/^(file:|blob:)/.test(r.url()))issues.push('외부 요청')});
   await p.goto(pathToFileURL(path.resolve(file)).href);
   assert.deepEqual(issues,[]);
   assert.equal(await p.locator('#warning').isVisible(),false,await p.locator('#warning').innerText());
   await p.waitForSelector('#space',{timeout:6000});
   const state=async()=>p.evaluate(()=>({part:+document.querySelector('#parts').value,frame:+document.querySelector('#timeRange').value,overflow:document.documentElement.scrollWidth-innerWidth,pressed:document.querySelectorAll('#partList [aria-pressed=true]').length}));
   const initial=await state();
   assert.ok((await p.locator('#parts option').first().innerText()).includes(firstCell));
   assert.deepEqual(initial,{part:atPeak,frame:peak,overflow:0,pressed:1});
   await verify(p,'mainPeak',max-273.15);
   const canvas=async()=>p.evaluate(()=>{
    const c=document.querySelector('#space'),g=c.getContext('2d');
    const n=g.getImageData(0,0,c.width,c.height).data;
    let count=0;for(let i=3;i<n.length;i+=4)if(n[i]>240)count++;
    return [count/(c.width*c.height),c.width,c.height];
   });
   const pixels=await canvas();
   assert.ok(pixels[0]>.019,'빈 화면 '+JSON.stringify(pixels));
   if([1366,390,320,821,1440].includes(width))await p.screenshot({path:out+width+'.png',fullPage:true});
   const click=async id=>await p.locator('#'+id).click({timeout:3000});
   if(width===1366){
    await click('top');
    const bounds=await p.locator('#space').boundingBox();
    let toggle=false;
    for(let yy=0.28;yy<0.73&&!toggle;yy+=0.11)for(let xx=0.24;xx<0.75&&!toggle;xx+=0.08){
     const x=bounds.x+bounds.width*xx,y=bounds.y+bounds.height*yy;
     await p.mouse.move(x,y);
     const tip=await p.locator('#probe').textContent();
     if((await p.locator('#probe').isVisible()) && tip.includes(firstCell)){
      await p.mouse.click(x,y);assert.equal((await state()).part,0);toggle=true;
     }
    }
    assert.ok(toggle,firstCell+' 위치를 선택할 수 없음');
    await click('reset');
    const graph=await p.locator('#graph').boundingBox();
    await p.mouse.click(graph.x+1,graph.y+38);assert.equal((await state()).frame,0);
    await click('peakButton');
   }
   if((await state()).frame!==last)await click('end');assert.equal((await state()).frame,last);
   await verify(p,'balance',Number(data[last][6]),.00000501);
   await click('prev');assert.equal((await state()).frame,last-1);
   await click('next');await click('play');
   await p.waitForFunction(m=>+document.querySelector('#timeRange').value<m,last,{timeout:2500});
   await click('play');await click('peakButton');
   assert.equal((await state()).frame,peak);
   await click('top');await click('rotate');await click('zoomIn');await click('zoomOut');await click('reset');
   await click('plate');
   if(atPeak===cells)await click('plate');
   assert.equal((await state()).part,cells);
   assert.equal(await p.locator('#cutText').innerText(),'판 단면 높이');
   await p.locator('#cut').focus();await p.keyboard.press('Home');assert.equal(await p.locator('#cut').inputValue(),'0');
   await click('plate');await p.locator('#parts').selectOption('0');await verify(p,'center',Number(data[peak][8])-273.15);
   await p.locator('#cut').focus();await p.keyboard.press('End');
   await click('autoScale');await click('theme');
   await p.locator('#space').focus();await p.keyboard.press('ArrowLeft');await p.keyboard.press('Home');
   await click('help');assert.ok(await p.locator('#guide').isVisible());await p.keyboard.press('Escape');
   assert.equal((await state()).overflow,0);
   if(width===1366 || width===390){
    await click('peakButton');await click('save');
    for(const id of ['saveModel','saveHistory','saveSlice']){
     const received=p.waitForEvent('download',{timeout:6000});await click(id);
     const download=await received;
     const b=fs.readFileSync(await download.path());
     if(id==='saveModel')assert.equal(b.equals(raw('case.toml')),true);
     if(id==='saveHistory')assert.equal(b.equals(raw('history.csv')),true);
     if(id==='saveSlice'){
      const [header,...slice]=rows(b);
      assert.deepEqual(header,['part','x_m','y_m','z_m','time_s','temperature_K']);
      assert.equal(slice.length,field.length);
      for(let j=0;j<slice.length;j++){
       const r=slice[j],orig=field[j];
       assert.equal(r[0],orig[0]);
       assert.deepEqual(r.slice(1).map(Number),[...orig.slice(1,4).map(Number),+fieldNames[4+peak],+orig[4+peak]]);
      }
     }
     await download.delete();
    }
    await p.keyboard.press('Escape');
   }
   assert.deepEqual(issues,[]);
   console.log(engine,width,initial.frame,initial.part,pixels[0].toFixed(3),'OK');
   await p.close();
  }
  console.log('PASS',engine,cells,data.length,field.length,max-273.15);
 }finally{await browser.close()}
})().catch(error=>{console.error(error.stack);process.exitCode=1});
