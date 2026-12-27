const assert=require('node:assert/strict');
const pw=require(process.env.PWPKG||'playwright');
const fs=require("node:fs"),path=require("node:path");
const [file,out,none,engine]=process.argv.slice(2);
const raw=JSON.parse(fs.readFileSync(file,"utf8").match(/const data=(\{.*\});/)[1]);
(async()=>{
 const browser=await pw[engine].launch({headless:true});
 try{
 const sizes=[320,360,390,575,624,626,755,796,810,940,960,1080,1320,1550];
 let count=0;
 for(const dark of [false,true]){
 const tab=await browser.newPage({viewport:{width:1320,height:1060},acceptDownloads:true,colorScheme:dark?"dark":"light"});
 const errors=[];tab.on("pageerror",e=>errors.push(e.message));tab.on("request",req=>{if(!/^(file|blob):/.test(req.url()))errors.push("request")});
 await tab.goto(require("node:url").pathToFileURL(path.resolve(file)).href);
 for(const width of sizes){
    await tab.setViewportSize({width,height:1060});
    const status=await tab.evaluate(()=>new Promise(r=>requestAnimationFrame(()=>requestAnimationFrame(()=>{
       const chart=document.querySelector("#chart");
       r([document.body.scrollWidth,document.documentElement.scrollWidth,chart.querySelectorAll("polyline").length,chart.viewBox.baseVal.width,chart.clientWidth,[...document.querySelectorAll("button,.metric,.box,.seg,select,.table,td")].filter(n=>n.scrollWidth>n.clientWidth+1).map(n=>n.id||n.className)]);
    }))));
    assert.ok(Math.max(...status.slice(0,2))<=width+1,JSON.stringify([width,status]));
    assert.equal(status[2],2);
    assert.ok(Math.abs(status[3]-status[4])<=1);
    assert.deepEqual(status[5],[],JSON.stringify([width,status]));
    if([320,390,810,1320].includes(width))await tab.screenshot({path:out+width+"-"+Number(dark)+".png",fullPage:true});
    count++;
 }
 for(const [j,expected] of ["0.00384","0.00748","0.01247","0.01323"].entries()){
   await tab.selectOption("#grid",String(j));
   assert.ok((await tab.textContent("#worst")).startsWith(expected));
   assert.ok((await tab.textContent("tr.current th")).includes(raw.candidate[j].dt+"초"));
   await tab.click("#maxdelta");
   if(j===0) await tab.screenshot({path:out+"detail-"+Number(dark)+".png",fullPage:true});
   assert.equal(await tab.textContent("#time"),"160초");
   assert.equal(await tab.getAttribute("#cell4","aria-pressed"),"true");
   assert.equal(await tab.locator("#chart polyline").count(),1);
   for(const k of [4,2,0,1,3]){
     await tab.click("#cell"+k);
     assert.equal(await tab.textContent("#title"),raw.cells[k]+"의 중심");
     assert.ok((await tab.textContent("#readout")).includes(raw.candidate[j].c[16][k].toFixed(5)));
   }
   await tab.click("#end");assert.ok(await tab.isDisabled("#next"));
   await tab.focus("#scrub");await tab.keyboard.press("Home");assert.ok(await tab.isDisabled("#prev"));
   await tab.keyboard.press("ArrowRight");assert.equal(await tab.textContent("#time"),"10초");
   await tab.click("#off");assert.equal(await tab.textContent("#time"),"300초");
   await tab.click("#temp");await tab.click("#prev");assert.equal(await tab.textContent("#time"),"290초");
   await tab.click("#next");assert.equal(await tab.textContent("#time"),"300초");
   const plot=await tab.locator("#chart").boundingBox();
   await tab.mouse.click(plot.x+53,plot.y+66);assert.equal(await tab.textContent("#time"),"0초");
   const pending=tab.waitForEvent("download");await tab.click("#download");let download=await pending;
   const csv=fs.readFileSync(await download.path(),"utf8").replace(/^\uFEFF/,"").trim().split(/\r?\n/);
   assert.equal(csv.length,306);
   for(let n=1;n<306;n++){
      const row=csv[n].split(","),i=(n-1)%5,t=Math.floor((n-1)/5);
      assert.equal(row[3],raw.cells[i]);assert.equal(+row[2],10*t);
      assert.equal(+row[4],raw.candidate[j].c[t][i]);assert.equal(+row[5],raw.refs[t][i]);
      assert.ok(Math.abs(+row[6]-raw.candidate[j].c[t][i]+raw.refs[t][i])<1.1e-10);
   }
   await download.delete();
 }
 assert.deepEqual(errors,[]);
 await tab.close();
 }
 console.log("ok",engine,count,"layouts",8*305,"csv rows");
 }finally{await browser.close()}
})().catch(e=>{console.error(e.stack);process.exitCode=1});
