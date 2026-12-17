// Run: node tests/web_settings_recording_test.js
const fs=require('node:fs'),path=require('node:path');
const source=fs.readFileSync(path.join(__dirname,'../main/stackchan/port_stage1/stage1_web.cpp'),'utf8');
(async()=>{
const check=(x,msg)=>{if(!x)throw Error(msg);};
const js=Array.from(source.matchAll(/<script[^>]*>([\s\S]*?)<\/script>/g),m=>m[1]).join('\n');
new Function(js);
const html=source.slice(source.indexOf('<!doctype html>'),source.indexOf('<script>'));
const ids=Array.from(html.matchAll(/\bid="([^"]+)"/g),m=>m[1]);
check(new Set(ids).size===ids.length,'duplicate HTML IDs');
const pages=Array.from(html.matchAll(/data-settings-page="([^"]+)"/g),m=>m[1]);
const links=Array.from(html.matchAll(/data-page="([^"]+)"/g),m=>m[1]);
check(pages.length===15&&links.length===15&&pages.every(p=>links.includes(p)),'page mapping');
check(html.includes('name="mouth_percent" form="voiceSettings"'),'mouth slider must keep original form owner');
check(html.indexOf('id="setupAudioFields"')>html.indexOf('data-settings-page="audio-output"')&&html.indexOf('id="setupAudioFields"')<html.indexOf('data-settings-page="wakeword"'),'speaker volume page');
check(js.includes("setupField(audio,'volume'"),'volume field must be rendered to audio output');
check(js.includes('const wakeDiagnosticPage=document.querySelector(\'[data-settings-page="wakeword"]\')'),'wake diagnostic visibility');
check(html.indexOf('id="sensorSettings_log"')>html.indexOf('data-settings-page="logs"'),'log settings page');
const start=js.indexOf('const recordEls='),end=js.indexOf('const convGain=',start);
check(start>=0&&end>start,'recording UI source');
const block=js.slice(start,end);
const page={hidden:true},els=new Map(),calls=[];
const el=id=>{if(!els.has(id))els.set(id,{disabled:true,textContent:'',value:0,max:1,handlers:{},addEventListener(type,fn){this.handlers[type]=fn;}});return els.get(id);};
const doc={hidden:false,getElementById:el,addEventListener(){}};
const win={addEventListener(){}};
let state={samples:0,target_samples:0,recording:false,available:false,can_start:true,reason:'idle'};
const fetch=async(url,opts)=>{
 calls.push({url,opts});
 if(opts.method==='POST'){
  const n=JSON.parse(opts.body).seconds;
  if(n>0)state={samples:0,target_samples:n*16000,recording:true,available:false,can_start:false,reason:'recording'};
  else if(n===0)state={...state,recording:false,available:true,can_start:true,reason:'stopped'};
  else state={samples:0,target_samples:0,recording:false,available:false,can_start:true,reason:'idle'};
 }
 return {ok:true,json:async()=>({...state})};
};
const run=new Function('document','window','setInterval','fetch','wakeDiagnosticPage',block+'\nreturn {pollRecording,recordCommand};');
const api=run(doc,win,()=>{},fetch,page);
check(calls.length===0,'no polling when initially hidden');
page.hidden=false;
await api.pollRecording();
check(calls.length===1&&!el('recordStart').disabled&&el('recordStop').disabled,'idle controls');
await api.recordCommand(5);
check(el('recordStart').disabled&&!el('recordStop').disabled&&el('recordDownload').disabled,'active controls');
await api.pollRecording();
page.hidden=true;state.samples=32000;
const prior=calls.length;await api.pollRecording();
check(calls.length>prior&&el('recordTime').textContent.includes('2.0 / 5.0'),'recording continues while navigating');
await api.recordCommand(0);
check(!el('recordDownload').disabled&&el('recordStop').disabled,'completed recording controls');
const after=calls.length;await api.pollRecording();
check(calls.length===after,'no hidden polling after recording');
page.hidden=false;await api.recordCommand(-1);
check(el('recordDownload').disabled,'discard recording');

 console.log('Web settings and recording tests passed');
})().catch(e=>{console.error(e);process.exitCode=1;});
