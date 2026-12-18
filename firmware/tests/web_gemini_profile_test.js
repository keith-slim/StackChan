// Run: node tests/web_gemini_profile_test.js (no browser dependency).
const fs=require('node:fs'),path=require('node:path'),assert=require('node:assert/strict');
const root=path.join(__dirname,'../main/stackchan/port_stage1');
const source=fs.readFileSync(path.join(root,'stage1_web.cpp'),'utf8');
const setup=fs.readFileSync(path.join(root,'setup_web.cpp'),'utf8');
const js=Array.from(source.matchAll(/<script[^>]*>([\s\S]*?)<\/script>/g),m=>m[1]).join('\n');
new Function(js);
assert.match(setup,/const std::string device_id = SystemInfo::GetMacAddress\(\);\s*cJSON_AddStringToObject\(root, "device_id", device_id.c_str\(\)\)/);
assert.match(js,/geminiProfile\.setDevice\(d\.device_id\)/);
const start=js.indexOf('const geminiProfile=(()=>{'),end=js.indexOf('async function setupLoad()',start);
assert(start>=0&&end>start);
const html=source.slice(source.indexOf('data-settings-page="device"'),source.indexOf('data-settings-page="deviceInfo"'));
assert(html.includes('id="geminiProfile"'));
for(const id of ['profileDeviceId','profileUrl','profileToken','profileLoad','profileModel','profileVoice','profileVoiceDetail','profileCatalogStatus','profileSave','profileState'])
 assert.equal((html.match(new RegExp('id="'+id+'"','g'))||[]).length,1,id);

class Element{
 constructor(tag='div'){this.tagName=tag.toUpperCase();this.children=[];this.handlers={};this.value='';this.textContent='';this.disabled=true;}
 append(child){child.parentElement=this;this.children.push(child);}
 replaceChildren(){this.children=[];this.value='';}
 get options(){return this.children.flatMap(c=>c.tagName==='OPTGROUP'?c.children:c.tagName==='OPTION'?[c]:[]);}
 get selectedOptions(){return this.options.filter(o=>o.value===this.value);}
 addEventListener(type,fn){this.handlers[type]=fn;}
 fire(type){return this.handlers[type]?.();}
}

(async()=>{
 const fields=new Map(),calls=[],storage=new Map();
 const el=id=>{if(!fields.has(id))fields.set(id,new Element());return fields.get(id);};
 const document={getElementById:el,createElement:tag=>new Element(tag)};
 const localStorage={getItem:k=>storage.get(k),setItem:(k,v)=>storage.set(k,v)};
 const id='aa:bb:cc:dd:ee:ff',id2='00:11:22:33:44:55';
 const voices=[{label:'女声（14種類）',voices:Array.from({length:14},(_,i)=>['female'+i,'明るい'])},{label:'男声（16種類）',voices:Array.from({length:16},(_,i)=>['male'+i,'落ち着いた'])}];
 const response={device_id:id,provider:'gemini',default_model:'default-model',default_voice:'Aoede',gemini_model:'live-model',gemini_voice:'female1',models:[{id:'live-model'},{id:'live-model'},{id:'second-model'}],fallback_models:['fallback-model'],voice_groups:voices};
 let reply=()=>({ok:true,json:async()=>response});
 const fetch=async(endpoint,opts)=>{calls.push({endpoint,opts});return reply(endpoint,opts);};
 const run=new Function('document','localStorage','fetch',js.slice(start,end)+'\nreturn geminiProfile;');
 const api=run(document,localStorage,fetch);
 const input=(id,value)=>{el(id).value=value;el(id).fire('input');};
 const click=id=>el(id).fire('click');
 assert(el('profileLoad').disabled&&el('profileSave').disabled);
 input('profileUrl','http://example.test:8099/manage');input('profileToken','test-settings-token');
 api.setDevice('invalid');assert(el('profileLoad').disabled);
 api.setDevice(id);assert(!el('profileLoad').disabled);
 await click('profileLoad');
 assert.equal(calls.length,1);const req=new URL(calls[0].endpoint);
 assert.equal(req.pathname,'/manage/api/device-gemini-profile');assert.equal(req.searchParams.get('device_id'),id);
 assert.equal(calls[0].opts.headers.Authorization,'Bearer test-settings-token');
 assert.equal(calls[0].opts.credentials,'omit');assert.equal(calls[0].opts.redirect,'error');assert.equal(calls[0].opts.cache,'no-store');
 assert.deepEqual([...storage.values()],['http://example.test:8099/manage/']);
 assert.equal(el('profileModel').value,'live-model');assert.equal(el('profileModel').options.length,3);
 assert.equal(el('profileVoice').options.length,31);assert.equal(el('profileVoice').value,'female1');
 assert.match(el('profileVoiceDetail').textContent,/女声.*明るい/);assert.match(el('profileCatalogStatus').textContent,/Google公式/);
 assert(!el('profileSave').disabled);
 api.setDevice(id);assert(!el('profileSave').disabled,'unrelated SETUP reload retains selection');
 reply=()=>({ok:true,json:async()=>({ok:true})});
 el('profileModel').value='second-model';el('profileVoice').value='male3';el('profileVoice').fire('change');
 assert.match(el('profileVoiceDetail').textContent,/男声.*落ち着いた/);
 await click('profileSave');assert.equal(calls.at(-1).opts.method,'PUT');
 assert.deepEqual(JSON.parse(calls.at(-1).opts.body),{gemini_model:'second-model',gemini_voice:'male3'});
 el('profileModel').value=el('profileVoice').value='';await click('profileSave');
 assert.deepEqual(JSON.parse(calls.at(-1).opts.body),{gemini_model:'',gemini_voice:''});
 assert.match(el('profileState').textContent,/保存しました/);
 input('profileToken','incorrect');assert(el('profileSave').disabled);
 reply=()=>({ok:false,status:401});await click('profileLoad');
 assert.match(el('profileState').textContent,/Settings token/);assert(el('profileSave').disabled);
 input('profileUrl','http://name:password@example.test');const prior=calls.length;await click('profileLoad');
 assert.equal(calls.length,prior,'URL credentials rejected before network');
 input('profileUrl','http://example.test:8099');input('profileToken','test-settings-token');
 reply=()=>({ok:true,json:async()=>({...response,catalog_error:'offline',models:[],gemini_model:'legacy-model',gemini_voice:'legacy-voice',provider:'other'})});
 await click('profileLoad');assert.match(el('profileCatalogStatus').textContent,/固定一覧.*Geminiではありません/);
 assert.equal(el('profileModel').value,'legacy-model');assert.equal(el('profileVoice').value,'legacy-voice');
 assert(el('profileModel').options.some(o=>o.value==='fallback-model'));
 reply=()=>({ok:true,json:async()=>({...response,device_id:id2})});await click('profileLoad');
 assert(el('profileSave').disabled);assert.match(el('profileState').textContent,/応答が不正/);
 let release;reply=()=>new Promise(resolve=>{release=resolve;});
 const pending=click('profileLoad');assert(el('profileLoad').disabled&&el('profileSave').disabled&&el('profileToken').disabled);
 const count=calls.length;await click('profileLoad');assert.equal(calls.length,count,'single-flight');
 api.setDevice(id2);release({ok:true,json:async()=>response});await pending;
 assert(el('profileSave').disabled,'stale response cannot authorize save for changed device');
 assert.equal(el('profileDeviceId').textContent,id2);
 api.setDevice('');assert(el('profileLoad').disabled&&el('profileSave').disabled);
 assert(!JSON.stringify([...storage]).includes('test-settings-token'));
 console.log('Gemini profile tests passed');
})().catch(e=>{console.error(e);process.exitCode=1;});
