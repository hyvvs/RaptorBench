/* Run with Node 18 or later. No browser, device or network. */
const assert=require("node:assert/strict"),fs=require("node:fs"),vm=require("node:vm");
const html=fs.readFileSync(__dirname+"/Flight_lab.html","utf-8");
const logic=html.split('<script id="exercise">')[1].split('</script>')[0];
const ui=html.split('<script>')[1].split('</script>')[0];
const exercise=vm.runInNewContext(logic+";exercise");
const trial=(scene,d=90,m=null,label='golden_eagle',record=null)=>exercise(scene,label,d,m,record).rows;
const last=(...args)=>trial(...args).at(-1);
for (const d of [NaN,-1,0,Infinity,null])assert.throws(()=>trial('open',d));
for (const m of [90,100,0,-1,NaN])assert.throws(()=>trial('open',90,m));
assert.throws(()=>trial('open',90,null,"unlisted"));
const states={blocked:/Both routes/,lost:/left the view/,turn:/doubled back/,slow:/plane can slow|slower than/,cross:/overlap/,missing:/Depth signal/,none:/No matching/};
for(const [scene,reason] of Object.entries(states)){
 const final=last(scene);
 assert.ok(final.stop);
 assert.match(final.why,reason);
 if(['none','missing','cross','lost'].includes(scene))assert.equal(final.range_m,null);
}
for(const scene of ['open','detour']){
 const a=trial(scene);
 assert.equal(a.at(-1).state,'Complete');
 assert.ok(Math.abs(a.at(-1).range_m-90)<3);
 assert.ok(a.some(r=>r.speed>16)&&a.some(r=>r.speed<14));
 assert.equal(a.some(r=>r.state==='Detour'),scene==='detour');
}
const gaps=trial("detour").map(r=>r.range_m).filter(Number.isFinite);
console.log("90 m detour, closest and final:",Math.min(...gaps),gaps.at(-1));
assert.match(last("detour",90,80).why,/minimum/);
assert.ok(last("open",100).range_m>last("open",80).range_m);
assert.notEqual(trial("open",90,null,'red_kite').find(s=>s.locked).t,
                trial("open",90,null,'golden_eagle').find(s=>s.locked).t);
let checks=0;
for(const label of ['golden_eagle','red_kite','peregrine_falcon']){
 for(const scene of [...Object.keys(states),'open','detour']){
  for(const distance of [2,35,65,90,120,190,500,5000]){
   const {terrain,rows}=exercise(scene,label,distance,null);
   rows.forEach((s,i)=>{
    assert.ok(s.speed>=11&&s.speed<=21);
    assert.ok(i===0||rows[i-1].x<s.x);
    assert.ok(i===0||Math.abs(rows[i-1].speed-s.speed)<.161);
    assert.ok(i===0||!rows[i-1].stop);
    for(const tree of terrain.trees)assert.ok(Math.hypot(s.x-tree.x,s.y-tree.y)>tree.r+9);
    checks++;
   });
  }
 }
}
console.log("Checked",checks,"frames from 216 trials across nine scenarios.");
const samples=[0,.25,.5,.75,1,1.25].map((t,i)=>({t,frame:i,range_m:15+i,near_m:12+i,ground_mps:11,air_mps:null,rate:null}));
const record={track:34,segment:1,samples};
const replay=trial("open",90,null,"custom",record);
assert.equal(replay.find(row=>row.locked).t,1.5);
assert.match(replay.at(-1).why,/End of this recorded track/);
assert.equal(replay.at(-1).range_m,null);
assert.ok(replay[16].range_m>100);
assert.match(last("open",90,null,"custom",{samples:[{t:0,range_m:null}]}).why,/No depth/);
assert.equal(trial("open",90,null,"custom",{samples:samples.slice(0,2)}).some(r=>r.locked),false);
assert.match(last("open",90,null,"custom",{samples:[samples[0],{t:.8,range_m:1}]}).why,/Gap/);
// A small test double for the field bindings. It does not validate drawing or CSS.
function fixture(report){
 const controls={};
 function field(){
  return {value:'',textContent:'',style:{},validity:{valid:true},classList:{toggle(){}},
    get valueAsNumber(){return Number(this.value)},setAttribute(){},add(){},querySelector(){return this}};
 }
 for(const m of html.matchAll(/\bid="([^"]+)"/g))controls[m[1]]=field();
 for(const id of ['plotCursor','speedPlotCursor'])controls[id]=field();
 controls.bird.value='golden_eagle';controls.scene.value='detour';controls.speed.value='4';
 controls.recording.textContent=JSON.stringify(report);
 const env={document:{getElementById:id=>controls[id]},Option:function(){},requestAnimationFrame:()=>1,cancelAnimationFrame(){}};
 vm.runInNewContext(logic+'\n'+ui,env);
 return controls;
}
const demo=fixture(null);
demo.run.onclick();
assert.match(demo.error.textContent,/desired/);
demo.example.onclick();
assert.equal(demo.error.textContent,'');
assert.equal(demo.scrub.max,400);
demo.scrub.oninput({target:{value:'182'}});
assert.equal(demo.stage.textContent,'Detour');
demo.reset.onclick();
assert.match(demo.stage.textContent,/Searching/);
demo.minimum.value='80';
demo.run.onclick();
assert.match(demo.outcome.textContent,/1 sample/);
const station=fixture({source:"Camera station",desired_m:18,minimum_m:13,boot_at_zero_s:0,
 label:"golden_eagle",class_id:4,tracks:[record,{...record,segment:2,samples:[{...samples[0],range_m:null}]}]});
assert.equal(station.error.textContent,'');
assert.match(station.outcome.textContent,/2 samples/);
assert.match(station.reason.textContent,/Near estimate/);
station.simTab.onclick();station.example.onclick();
assert.equal(station.error.textContent,'');
station.reviewTab.onclick();
assert.equal(station.goal.value,18);
station.segment.value="1";station.segment.onchange();
assert.match(station.reason.textContent,/No reliable depth/);
assert.equal(station.play.disabled,true);
console.log("Timing, loss, user thresholds, selection, station replay and chart binding tests passed.");
const sample=fs.readFileSync(__dirname+'/Example_review.html','utf-8');
const read=JSON.parse(sample.split('type="application/json">')[1].split('</script>')[0]);
assert.equal(read.tracks.length,2);
assert.equal(read.tracks[0].samples.length,150);
assert.equal(read.tracks[1].samples.length,81);
assert.equal(read.ranged,213);
const example=fixture(read);
assert.match(example.outcome.textContent,/150\/150/);
example.segment.value='1';example.segment.onchange();
assert.match(example.outcome.textContent,/63\/81/);
example.scrub.oninput({target:{value:'40'}});
assert.match(example.reason.textContent,/No reliable depth/);
example.simTab.onclick();example.run.onclick();
assert.equal(example.error.textContent,'');
example.scrub.oninput({target:{value:example.scrub.max}});
assert.match(example.reason.textContent,/No depth/);
console.log('Packaged synthetic recording, analysis and virtual exercise verified.');
const usbData={...read,speed_source:"usb_hud_unverified",boot_at_zero_s:null};
const usb=fixture(usbData);
assert.equal(usb.error.textContent,'');
assert.match(usb.speedNote.textContent,/USB/);
assert.match(usb.speedNote.textContent,/unverified/i);
const guide=fs.readFileSync(__dirname+'/Start_here.html','utf-8');
const rangeExample=vm.runInNewContext(guide.split('<script id="geometry">')[1].split('</script>')[0]+';resolution');
const settings={baseline_m:.062,focal_px:1000,error_px:1,min_disparity_px:2,max_disparity_px:192};
assert.match(rangeExample(settings,90),/0.69 pixels.*unknown/);
assert.match(rangeExample(settings,10),/6.20 pixels.*8.61 and 11.92 m/);
assert.match(rangeExample(settings,NaN),/positive/);
console.log("USB display and calibration guide arithmetic passed.");
