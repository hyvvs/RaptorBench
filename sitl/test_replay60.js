/* Run the offline viewer against every archived trace, with a minimal DOM. */
"use strict";
const fs = require("node:fs");
const path = require("node:path");
const vm = require("node:vm");
const assert = require("node:assert/strict");
const html = fs.readFileSync(process.argv[2] || path.join(__dirname,"Flight_study60.html"),"utf8");
const scripts = [...html.matchAll(/<script[^>]*>([\s\S]*?)<\/script>/g)];
assert.equal(scripts.length,2);
const tests = JSON.parse(scripts[0][1]);
assert.equal(tests.length, Number(process.argv[3] || 30));
assert.equal(scripts[1][1], fs.readFileSync(path.join(__dirname,"replay60.js"),"utf8"));
const nodes = {};
for(const [,id] of html.matchAll(/\sid="([^"]+)"/g)) {
  assert.ok(!nodes[id], "duplicate ID " + id);
  nodes[id] = {
    options:[], attrs:{}, value:0,
    add(o) { this.options.push(o); },
    addEventListener(name,fn) { this[name]=fn; },
    setAttribute(k,v) { this.attrs[k]=String(v); }
  };
}
nodes.tracks.textContent = scripts[0][1];
const context={document:{getElementById:id=>nodes[id]},Option:class {
  constructor(label,index) {this.label=label;this.index=index;}
}};
vm.runInNewContext(scripts[1][1],context);
assert.equal(nodes.run.options.length,tests.length);
let frames=0;
for(const [i,r] of tests.entries()){
  nodes.run.value=i;
  nodes.run.change();
  assert.equal(nodes.verdict.textContent,r.outcome);
  assert.equal(+nodes.when.max,r.points.at(-1)[0]);
  for(let j=0;j<=100;j++){
    nodes.when.value=nodes.when.max*(j/100);
    nodes.when.input();
    assert.doesNotMatch(JSON.stringify(nodes),/NaN|Infinity|undefined/);
    const line=nodes.distance.attrs;
    assert.equal(+line.x2,43);
    assert.ok(Math.abs(+line.y2-r.side*4*(nodes.when.value-r.straight))<1e-8);
    frames++;
  }
  nodes.begin.click();
  assert.equal(+nodes.when.value,0);
  nodes.jump.click();
  assert.equal(+nodes.when.value,r.closest??+nodes.when.max);
  if(r.passed)assert.ok(Math.abs(parseFloat(nodes.apart.textContent)-parseFloat(r.outcome.split("with ")[1]))<.011);
}
console.log("Replayed",tests.length,"recordings across",frames,"positions.");
