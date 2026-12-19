// Optional UI smoke test. Only drives a server that reports simulation mode.
const {chromium} = require('playwright');
const assert = require('node:assert/strict');

// Use only the static UI of the already verified simulator. Replace the
// websocket entirely so this page has no controller or camera connection.
async function manualReadback(page){
  let socket, frame=0;
  const requests=[];
  await page.route('**/frame/top',route=>route.fulfill({
    headers:{'X-Frame-Stamp':String(++frame)},contentType:'image/svg+xml',
    body:'<svg xmlns="http://www.w3.org/2000/svg" width="640" height="480"/>'
  }));
  const arm={stage:'locked',rev:1,entryPath:null,error:'',message:'尚未解锁',
    pose:[250,0,220,0,60,0,0],manualMode:'teaching',manualDetail:'示教模式 · 6/6 轴'};
  const state={type:'state',stamp:1,epoch:2,running:false,busy:false,arms:{
    a:{...arm,rawGrip:-1.1,jointIssue:'J2=-0.307° 实测关节角超出保持目标范围'},
    b:{...arm,rawGrip:-0.7,manualMode:'move_j',manualDetail:'CAN / MOVE J'} }};
  await page.routeWebSocket('**/ws',ws=>{
    ws.onMessage(data=>{
      if(socket){
        const request=JSON.parse(data);
        if(request.type!=='heartbeat')requests.push(request);
        return;
      }
      socket=ws;
      ws.send(JSON.stringify({type:'init',mode:'live',protocol:3,handoffVersion:2,
        arms:{a:{can:'virtual-a',tool:145},b:{can:'virtual-b',tool:145}},cameras:{top:'模拟画面'},
        gripMax:100,speedPercent:1,stepOptions:{linear:[10,20,50],angular:[1,2,5]}}));
      ws.send(JSON.stringify(state));
    });
  });
  await page.reload();
  await page.getByText('示教已停 · 只读',{exact:true}).waitFor();
  assert.equal(await page.locator('[data-arm=b] .arm-status').textContent(),'MOVE J · 只读');
  assert.match(await page.locator('#result').textContent(),/J2=-0\.307°/);
  assert.equal(await page.locator('.move:enabled, .unlock:visible').count(),0);
  assert.equal(await page.locator('#a-m6').textContent(),'0.0');
  state.arms.a={...arm,pose:null,manualMode:null,error:'目标角度超限 (status=4)'};
  socket.send(JSON.stringify(state));
  await page.locator('#result').filter({hasText:'status=4'}).waitFor();
  assert.equal(await page.locator('#a-m6').textContent(),'—');
  assert.equal(requests.length,0);
  await page.locator('#autoTakeover').uncheck();
  await page.locator('#cameras .online').waitFor();
  const update=(id,fields)=>{
    state.arms[id]={...arm,manualMode:null,manualDetail:'',rev:++state.epoch,...fields};
    socket.send(JSON.stringify(state));
  };
  const a=page.locator('#a-unlock'),b=page.locator('#b-unlock');
  update('a',{entryPath:'verify'});
  await a.waitFor();
  await a.hover();
  await page.mouse.down();
  update('a',{entryPath:'powered_teach'});
  await page.locator('#a-unlock-note').waitFor();
  await page.mouse.up();
  await page.getByText('状态已变化，请核对后重新点击').waitFor();
  assert.equal(requests.length,0);
  for(const [id,button,path] of [['a',a,'powered_teach'],['b',b,'verify'],
      ['a',a,'powered_joint'],['b',b,'teach_hold'],['a',a,'joint_hold']]){
    const index=requests.length;
    update(id,{entryPath:path});
    await page.waitForSelector('#'+id+'-unlock:enabled:visible');
    assert.equal(await page.locator('#'+id+'-unlock-note').isVisible(),path!=='verify');
    await button.click();
    assert.equal(await page.locator('dialog[open]').count(),0);
    assert(await button.isDisabled());
    await button.evaluate(el=>el.click());
    assert.equal(requests.length,index+1);
    const r=requests[index];
    assert.deepEqual([r.arm,r.type,r.entryPath,r.epoch,r.source],[id,'unlock',path,state.epoch,'top']);
  }
  state.running=true;
  update('a',{stage:'prepared',mine:true});
  await page.waitForSelector('#a-unlock:enabled:visible');
  await a.click();
  assert(await page.locator('#confirm').isVisible());
  assert(await page.locator('#enable').isDisabled());
  await page.locator('#ack').check();
  assert(await page.locator('#enable').isEnabled());
  update('a',{stage:'locked',error:'反馈变化'});
  await page.locator('#confirm').waitFor({state:'hidden'});
  assert(requests.every(r=>r.type==='unlock'));
  console.log('Mocked live: one-click unlock, stale input, duplicate clicks and power confirmation passed');
}

(async()=>{
  const browser = await chromium.launch({executablePath:process.env.CHROME || '/usr/bin/google-chrome',
    args:['--disable-gpu','--disable-background-networking','--disable-dev-shm-usage']});
  try{
    const page = await browser.newPage({viewport:{width:1440,height:900}});
    const errors=[];
    page.on('pageerror',e=>{errors.push(String(e));console.log(e)});
    page.on('console',m=>{if(m.type()==='error')console.log(m.text())});
    page.setDefaultTimeout(5000);
    const url=process.env.SIM_URL || 'http://127.0.0.1:18083/';
    await page.goto(url);
    await page.waitForSelector('#mode[data-mode=sim],#mode[data-mode=sim-feedback]');
    if(await page.locator('#mode[data-mode=sim-feedback]').count()){
      await page.waitForSelector('#drawing svg [data-model]');
      const powered=process.env.SIM_HANDOFF==='powered';
      const clickUnlock=async(arm,button)=>{
        const b=page.locator('#'+arm+'-unlock');
        await page.waitForSelector('#'+arm+'-unlock:enabled:visible');
        assert.equal(await b.textContent(),button);
        await b.click();
        assert.equal(await page.locator('#confirm').isVisible(),false);
      };
      for(const arm of ['a','b']){
        const name=arm.toUpperCase()+' 臂';
        const panel=page.locator('.arm-panel[data-arm='+arm+']');
        assert.equal(await panel.locator('.move:enabled').count(),0);
        if(powered){
          await clickUnlock(arm,'模拟带电切换');
        }else{
          await clickUnlock(arm,'退出示教');
          await page.waitForSelector('.arm-panel[data-arm='+arm+'][data-stage=prepared]');
          assert.equal(await page.locator('.move:enabled').count(),0);
          const power=panel.locator('.unlock');
          assert.equal(await power.textContent(),'使能 '+name);
          await power.click();
          assert.equal(await page.locator('#confirm h2').textContent(),'确认仿真操作');
          assert.equal(await page.locator('#enable').textContent(),'确认使能');
          await page.locator('#enable').click();
        }
        await page.waitForSelector('#'+arm+'-forward:enabled');
        assert.equal(await panel.locator('.arm-status').textContent(),'MOVE P · 就绪');
        await page.locator('#'+arm+'-forward').click();
        await page.waitForFunction(id=>document.getElementById(id+'-m0').textContent==='240.0' &&
          document.getElementById(id+'-forward').disabled===false,arm);
      }
      await page.locator('#stop').click();
      await page.waitForSelector('#b-unlock:visible:enabled');
      assert.equal(await page.locator('.move:enabled').count(),0);
      await clickUnlock('a','解锁 A 臂');
      await page.waitForSelector('#a-forward:enabled');
      assert(await page.locator('#b-forward').isDisabled());
      await manualReadback(page);
      assert.deepEqual(errors,[]);
      console.log(powered?'Powered':'Staged','virtual handoff, both arms, step, stop and rejoin passed');
      return;
    }
    const shot=async(name)=>page.screenshot({path:'/tmp/piper-control-'+name+'.png',fullPage:true});
    await page.waitForSelector('#b-forward:enabled');
    const controls=page.locator('#arms button[data-action]:visible');
    const checkLayout=async()=>{
      assert.equal(await controls.count(),20);
      const buttons=await controls.evaluateAll(els=>els.map(b=>{
        const r=b.getBoundingClientRect();
        return {id:b.id,label:b.getAttribute('aria-label'),x:r.x,y:r.y,w:r.width,h:r.height};
      }));
      assert.equal(new Set(buttons.map(b=>b.label)).size,20);
      assert.equal(new Set(buttons.map(b=>b.id)).size,20);
      assert(buttons.every(b=>b.h>=40&&b.w>=60));
      assert.equal(await page.evaluate(()=>document.body.scrollWidth),page.viewportSize().width);
      if(page.viewportSize().width>=961){
        assert(buttons.every(b=>b.y+b.h<=page.viewportSize().height));
        assert(await page.locator('#stop').evaluate(el=>el.getBoundingClientRect().bottom<=innerHeight));
      }
      for(let i=0;i<10;i++){
        assert(buttons[i].x<buttons[i+10].x);
        assert.equal(buttons[i].y,buttons[i+10].y);
      }
    };
    const read=async (arm,i)=>Number(await page.locator('#'+arm+'-m'+i).textContent());
    const act=async (arm,id,i,target)=>{
      const other=arm==='a'?'b':'a';
      const before=await read(other,i);
      await page.locator('#'+arm+'-'+id).click();
      await page.waitForFunction(([arm,i,target])=> +document.getElementById(arm+'-m'+i).textContent===target &&
        document.querySelector('#stage strong').textContent==='模拟就绪',[arm,i,target]);
      assert.equal(await read(other,i),before);
    };
    await checkLayout();
    const images=page.locator('#cameras img:visible');
    const channels=['top','wrist_a','wrist_b'];
    const waitAll=()=>page.waitForFunction(()=> {
      const frames=[...document.querySelectorAll('#cameras .online img')];
      return frames.length===3 && frames.every(f=>f.naturalWidth===640 && f.naturalHeight===480 &&
        f.getBoundingClientRect().width>80 && f.getBoundingClientRect().height>80) &&
        document.getElementById('online').textContent==='3/3 在线';
    },null,{timeout:18000});
    if(await page.locator('#sources button[value=cameras]').count()){
      await waitAll();
      assert.deepEqual(await page.locator('#cameras .camera').evaluateAll(els=>els.map(e=>e.dataset.camera)),channels);
      const urls=()=>images.evaluateAll(els=>els.map(e=>e.src));
      const initial=await urls();
      await page.waitForTimeout(1500);
      const rates=await page.locator('.camera .rate').allTextContents();
      console.log('All three camera images visible, refresh rates:',rates);
      assert.equal(initial.length,3);
      assert((await urls()).every((v,i)=>v!==initial[i]));
      if(process.env.CAMERA_PREVIEW_DIR) {
        for(const [width,height] of [[1280,800],[1366,720],[390,844]]){
          await page.setViewportSize({width,height});
          await waitAll();
          await checkLayout();
          assert.equal(await page.evaluate(()=>document.body.scrollWidth),width);
          await page.screenshot({path:process.env.CAMERA_PREVIEW_DIR+'/cameras-'+width+'.png',fullPage:true});
        }
        await page.setViewportSize({width:1280,height:800});
      }
      await act('b','open',6,100);
      await act('a','close',6,0);
      await waitAll();
      assert.equal(await images.count(),3);
      const wrist=page.locator('[data-camera=wrist_b]');
      await wrist.click();
      assert.equal(await images.count(),1);
      await wrist.click();
      await waitAll();
      await page.route('**/frame/wrist_b',route=>route.fulfill({status:202,body:'{}'}));
      await page.waitForFunction(()=>document.getElementById('online').textContent==='2/3 在线');
      assert.equal(await wrist.locator('img:visible').count(),0);
      const before=await urls();
      await page.waitForTimeout(500);
      assert.equal(before.length,2);
      assert((await urls()).every((v,i)=>v!==before[i]));
      await page.unroute('**/frame/wrist_b');
      await waitAll();
      console.log('Direct A/B gripper, zoom, isolated stream loss and recovery passed');
      await page.locator('#sources button[value=sim]').click();
    }
    await page.waitForSelector('#drawing svg');
    assert.equal(await page.locator('.arm-panel').count(),2);
    assert.equal(await page.locator('[data-model]').count(),2);
    await shot('wide');
    for(const [width,height] of [[1280,800],[1366,720],[390,844]]){
      await page.setViewportSize({width,height});
      await page.waitForTimeout(150);
      await checkLayout();
      await shot(width);
      console.log(width,await page.evaluate(()=>[document.body.scrollWidth,document.body.scrollHeight]));
    }
    await page.setViewportSize({width:1280,height:800});
    const selected=async group=>Number(await page.locator('#'+group+' button[aria-pressed=true]').getAttribute('value'));
    const choices=async group=>page.locator('#'+group+' button').allTextContents();
    assert.deepEqual(await choices('linear'),['10 mm','20 mm','50 mm']);
    assert.deepEqual(await choices('angular'),['1°','2°','5°']);
    assert.equal(await selected('linear'),10);
    assert.equal(await selected('angular'),1);
    for(const arm of ['a','b']){
      for(const [plus,minus,i,sign] of [['forward','back',0,-1],['left','right',1,1],['up','down',2,1],['pitch_up','pitch_down',4,1]]){
        const old=await read(arm,i);
        await act(arm,plus,i,old+sign*(i===4?1:10));
        await act(arm,minus,i,old);
      }
      console.log(arm,'all eight translation and pitch actions passed');
    }
    for(const [size,degrees] of [[10,5],[20,1],[50,2]]){
      const previousAngle=await selected('angular');
      await page.locator('#linear button[value="'+size+'"]').click();
      assert.equal(await selected('angular'),previousAngle);
      await page.locator('#angular button[value="'+degrees+'"]').click();
      assert.equal(await selected('linear'),size);
      await act('a','forward',0,250-size);
      await act('a','back',0,250);
      await act('b','pitch_up',4,60+degrees);
      await act('b','pitch_down',4,60);
      for(const arm of ['a','b']){
        if(await read(arm,6)===100)await act(arm,'close',6,0);
        await act(arm,'open',6,100);
        assert(await page.locator('#'+arm+'-open').isDisabled());
        await act(arm,'close',6,0);
        assert(await page.locator('#'+arm+'-close').isDisabled());
      }
    }
    console.log('A and B one-click gripper independent of all three step sizes passed');
    await page.locator('#angular button').first().click();
    await act('b','pitch_up',4,61);
    await page.locator('#linear button').nth(1).click();
    await act('a','up',2,240);
    await page.locator('#help').click();
    await page.locator('#guide .dismiss').click();
    await page.locator('#expand').click();
    assert(await page.locator('#screen.expanded').isVisible());
    await page.locator('#expand').click();
    await page.locator('#a-forward').evaluate(b=>{b.click();b.click();document.querySelector('#b-left').click()});
    await page.waitForTimeout(700);
    assert.equal(await read('a',0),230);
    assert.equal(await read('b',1),0);
    await page.keyboard.press('Escape');
    await page.locator('#a-unlock:enabled').waitFor();
    assert.equal(await page.locator('.move:enabled').count(),0);
    await page.locator('#b-unlock').click();
    await page.locator('#b-forward:enabled').waitFor();
    assert(await page.locator('#a-forward').isDisabled());
    await page.locator('#a-unlock').click();
    await page.locator('#a-forward:enabled').waitFor();
    await page.locator('#stop').click();
    await page.locator('#b-unlock:enabled').waitFor();
    assert.equal(await page.locator('.move:enabled').count(),0);
    assert.deepEqual(errors,[]);
    console.log('UI tests passed');
  }finally{await browser.close()}
})().catch(e=>{console.error(e);process.exitCode=1});
