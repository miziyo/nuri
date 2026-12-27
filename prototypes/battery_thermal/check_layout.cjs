// 실제 편집 화면에서 배치, 입력 검증과 내려받기를 확인한다.
const assert=require("node:assert/strict"),fs=require("node:fs"),path=require("node:path");
const {pathToFileURL}=require("node:url"),pw=require(process.env.PWPKG||"playwright");
const [file,out,kind,engine]=process.argv.slice(2);
(async()=>{
 const browser=await pw[engine].launch({headless:true});
 try{
  const sizes=kind==="demo"?[1320,390]:[1320,390,320,750,800,930,1024,1550];
  for(const width of sizes){
    const page=await browser.newPage({viewport:{width,height:width>1100?850:864},colorScheme:width===390||width===930?"dark":"light",acceptDownloads:true});
    page.setDefaultTimeout(5500);
    const errors=[];
    page.on("request",r=>{if(!/^(file|blob):/.test(r.url()))errors.push(r.url())});
    page.on("pageerror",e=>errors.push(e.message));
    await page.goto(pathToFileURL(path.resolve(file)).href);
    const el=id=>page.locator("#"+id),click=id=>el(id).click(),text=id=>el(id).innerText(),fill=(id,t)=>el(id).fill(String(t));
    const check=async label=>{
       const spills=await page.evaluate(()=>Array.from(document.querySelectorAll("body,header,main,.panel,.segment,.header,.fields,.sizes,.move,#shape,button")).filter(o=>o.clientWidth&&o.scrollWidth>o.clientWidth+2).map(o=>[o.id||o.className,o.scrollWidth-o.clientWidth]));
       assert.deepEqual(spills,[],width+" "+label+JSON.stringify(spills));assert.deepEqual(errors,[]);
    };
    if(width===1320||width===390)await page.screenshot({path:out+width+".png",fullPage:true});
    assert.deepEqual(errors,[]);
    const count=(kind==="flat"||kind==="named")?1:kind==="four"?4:5;
    assert.equal(await page.locator("#shape [data-cell]").count(),count);
    assert.equal(await page.locator("#choices button").count(),count);
    if(kind==="named")assert.ok((await text("selected")).includes("전지 셀 A"));
    await check("start");
    await click("topView");assert.equal(await el("topView").getAttribute("aria-pressed"),"true");
    if(count===5){
      assert.equal(await text("plate"),"96 × 64 mm");
      assert.equal(await text("height"),"56 mm");
      assert.equal(await text("arrange"),"3열 × 2행");
      await page.locator('#shape g[data-cell="2"] polygon').first().click();
      assert.ok((await text("selected")).includes("C03"));
      await fill("col",1);await fill("row",1);
      assert.equal(await text("verb"),"자리 바꾸기");
      await click("relocate");assert.equal(await el("col").inputValue(),"1");
      assert.ok((await page.locator("#choices button").first().getAttribute("aria-label")).includes("3열"));
      await click("back");assert.equal(await el("col").inputValue(),"3");
      await click("rotate");assert.equal(await text("plate"),"64 × 96 mm");
      await fill("cols",0);assert.ok(await el("downloadFile").isDisabled());
      await fill("cols",2);assert.ok(await el("save").isDisabled());
      await click("compact");assert.ok(await el("save").isEnabled());assert.equal(await text("arrange"),"2열 × 3행");
      await click("auto");assert.equal(await text("arrange"),"3열 × 2행");
      await click("back");assert.equal(await text("arrange"),"2열 × 3행");
      assert.equal(await el("auto").isChecked(),false);assert.equal(await el("cols").inputValue(),"2");
      await click("reset");
    }
    await fill("plateH","0.05");assert.match(await text("grid"),/계산량/);
    await click("reset");
    await fill("col",0);assert.ok(await el("relocate").isDisabled());await click("reset");
    await fill("gapY",0);assert.ok(await el("save").isDisabled());await check("error");
    await fill("gapY","6");await fill("coolant",-273.15);assert.ok(await el("downloadFile").isDisabled());
    await fill("coolant",-10);assert.ok(await el("save").isEnabled());await click("reset");
    await click("iso");await check("reset");
    if(count===5){
       await fill("row",2);await fill("col",2);await click("relocate");
       await fill("width",26);await fill("coolant",20);
       assert.equal(await text("plate"),"102 × 64 mm");
       assert.equal(await text("verb"),"이동");
    }
    const [d]=await Promise.all([page.waitForEvent("download"),click(width===320?"downloadFile":"save")]);
    assert.match(d.suggestedFilename(),/\.layout\.toml$/);
    const content=fs.readFileSync(await d.path(),"utf8");
    assert.equal(content.split("[[thermal_layout.cell]]").length-1,count);
    assert.ok(content.includes("[thermal_inertia]")&&!content.includes("OpenCircuitVoltage"));
    if(count===5){
      assert.ok(content.includes("pitch_m = [0.034, 0.032]"));
      assert.ok(content.includes('id = "셀-05"\nslot = [1, 1]'));
      assert.ok(content.includes("coolant_K = 293.15"));
    }
    if(kind==="named")assert.ok(content.includes('id = "전지 셀 A"'));
    if(width===1320)fs.writeFileSync(out+"roundtrip.toml",content,{flag:"wx"});
    else assert.equal(content,fs.readFileSync(out+"roundtrip.toml","utf8"));
    await check("save");
    await page.close();
    console.log(engine,width,kind,"ok");
  }
 }finally{await browser.close()}
})().catch(e=>{console.error(e);process.exitCode=1});
