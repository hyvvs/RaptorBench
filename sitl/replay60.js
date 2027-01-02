/* Self-contained SIH track viewer. All distances in the plot are metres. */
(() => {
  "use strict";
  const get = id => document.getElementById(id);
  const runs = JSON.parse(get("tracks").textContent);
  const picker = get("run"), time = get("when");
  const attr = (id, fields) => {
    for (const [k,v] of Object.entries(fields)) get(id).setAttribute(k, v);
  };
  const path = pts => pts.map(p => p[1] + "," + p[2]).join(" ");
  let run;
  function show() {
    const t = Number(time.value), pts = run.points;
    const i = Math.max(1, pts.findIndex(p => p[0] >= t));
    const a = pts[i-1], b = pts[i], fraction = (t-a[0])/(b[0]-a[0]);
    const x = a[1]+(b[1]-a[1])*fraction, y = a[2]+(b[2]-a[2])*fraction;
    const cross = run.side*4*(t-run.straight);
    const heading = Math.atan2(b[2]-a[2], b[1]-a[1])*180/Math.PI;
    attr("flown",{points:path([...pts.slice(0,i),[t,x,y]])});
    attr("plane",{transform:"translate("+x+" "+y+") rotate("+heading+")"});
    attr("contact",{transform:"translate(43 "+cross+")"});
    attr("distance",{x1:x,y1:y,x2:43,y2:cross});
    get("readout").textContent = t.toFixed(2)+" s of "+(+time.max).toFixed(2)+" s";
    get("apart").textContent = Math.hypot(x-43,y-cross).toFixed(2)+" m apart";
    time.setAttribute("aria-valuetext",get("readout").textContent+", "+get("apart").textContent);
  }
  function select() {
    run = runs[+picker.value];
    const end = run.points.at(-1)[0];
    const xs=run.points.map(p=>p[1]), ys=run.points.map(p=>Math.abs(p[2]));
    const low=Math.min(-6,Math.floor(Math.min(...xs))-4);
    const high=Math.max(108,Math.ceil(Math.max(...xs))+4);
    const h=Math.max(28,Math.ceil(Math.max(...ys))+4,
      Math.ceil(4*Math.max(run.straight, end-run.straight))+5);
    attr("map",{viewBox:[low,-h,high-low,2*h].join(" ")});
    attr("grid",{x:low,y:-h,width:high-low,height:h*2});
    attr("axis",{x1:low,x2:high});
    attr("obstaclePath",{y1:run.side*4*(-run.straight),y2:run.side*4*(end-run.straight)});
    attr("recording",{points:path(run.points)});
    time.max=end;
    time.value=run.closest ?? end;
    get("jump").textContent=run.closest === null ? "End of recording" : "Closest approach";
    get("verdict").textContent=run.outcome;
    get("verdict").className=run.passed ? "pass" : "fail";
    get("timing").textContent=run.timing;
    show();
  }
  runs.forEach((v,i)=>picker.add(new Option(v.label,i)));
  picker.addEventListener("change",select);
  time.addEventListener("input",show);
  get("jump").addEventListener("click",()=>{time.value=run.closest ?? time.max;show();});
  get("begin").addEventListener("click",()=>{time.value=0;show();});
  select();
})();
