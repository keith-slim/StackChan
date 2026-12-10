// Run: node tests/web_sensor_monitor_test.js
const fs=require('node:fs'),path=require('node:path'),vm=require('node:vm'),assert=require('node:assert/strict');
const source=fs.readFileSync(path.join(__dirname,'../main/stackchan/port_stage1/stage1_web.cpp'),'utf8');
const js=Array.from(source.matchAll(/<script[^>]*>([\s\S]*?)<\/script>/g),m=>m[1]).join('\n');
new vm.Script(js);
const block=js.slice(js.indexOf('const sensorGroups='),js.indexOf('// Avoid concurrent large JSON responses'));
const elements=new Map(),page={hidden:true};
function el(id){
 if(!elements.has(id))elements.set(id,{value:'',checked:false,disabled:true,textContent:'',listeners:{},checkValidity:()=>true,addEventListener(type,fn){this.listeners[type]=fn;}});
 return elements.get(id);
}
const calls=[];
const context=vm.createContext({
 document:{hidden:false,querySelector:()=>page,getElementById:el,addEventListener(){}},
 window:{addEventListener(){}},setInterval(){},fetch(url,opts){return new Promise(resolve=>calls.push({url,opts,resolve}));}
});
vm.runInContext(block,context);
const run=s=>vm.runInContext(s,context);
const settings={ltr_enabled:0,als_gain:1,als_ms:100,proximity_threshold:500,camera_monitor:0,resolution:320,camera_override:0,target_y:72,auto_exposure:1,exposure_lines:300,global_gain:20,pre_limit:64,post_limit:160,log_enabled:1,log_seconds:60};
function respond(call,c=settings){call.resolve({ok:true,json:async()=>({settings:{...c},snapshot:{sampled_ms:1,age_ms:10,vision_ms:0,lux:2,revision:1,applied_revision:1,apply_rc:0,resolution_width:320,resolution_default:320,resolution_rc:0,ltr_rc:0,camera_rc:0}})});}
const tick=()=>new Promise(resolve=>setImmediate(resolve));
(async()=>{
 assert.equal(calls.length,0);
 page.hidden=false;
 let p=run('readSensors()');assert.equal(calls.length,1);
 respond(calls[0]);await p;
 assert.equal(el('sensorSave_ltr').disabled,false);
 assert.match(el('sensorLive').textContent,/測定: 停止/);
 await run('readSensors()');assert.equal(calls.length,1); // log checkbox alone must not poll
 p=run('readSensors("camera")');assert.equal(calls.length,2);
 assert.equal(el('sensorSave_ltr').disabled,true);
 respond(calls[1],{...settings,camera_monitor:1});await p;
 p=run('readSensors()');assert.equal(calls.length,3);
 assert.equal(el('sensorSave_camera').disabled,false); // no flashing during poll
 await run('readSensors()');assert.equal(calls.length,3); // no duplicate GET
 el('sensor_ltr_enabled').checked=true;
 const save=el('sensorSettings_ltr').listeners.submit({preventDefault(){}});
 assert.equal(el('sensorSave_ltr').disabled,true);
 assert.equal(calls.length,3); // explicit save waits for outstanding GET
 respond(calls[2],{...settings,camera_monitor:1});await p;await tick();
 assert.equal(calls.length,4);
 assert.equal(calls[3].opts.method,'POST');
 assert.equal(JSON.parse(calls[3].opts.body).ltr_enabled,1);
 respond(calls[3],{...settings,camera_monitor:1,ltr_enabled:1});await save;
 assert.equal(el('sensorSave_ltr').disabled,false);
 p=run('readSensors()');assert.equal(calls.length,5);
 const reload=run('readSensors("camera")');
 assert.equal(calls.length,5);assert.equal(el('sensorReload_camera').disabled,true);
 respond(calls[4],{...settings,camera_monitor:1,ltr_enabled:1});await p;await tick();
 assert.equal(calls.length,6);
 respond(calls[5],settings);await reload;
 assert.equal(el('sensorReload_camera').disabled,false);
 await run('readSensors()');assert.equal(calls.length,6);
 assert.match(el('sensorLive').textContent,/GC0308: 監視停止/);
 console.log('Web sensor monitor tests passed');
})().catch(e=>{console.error(e);process.exitCode=1;});
