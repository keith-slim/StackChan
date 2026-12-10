// Run: node tests/web_lifecycle_log_test.js
const fs=require('node:fs'),path=require('node:path'),vm=require('node:vm');
const source=fs.readFileSync(path.join(__dirname,'../main/stackchan/port_stage1/stage1_web.cpp'),'utf8');
const js=Array.from(source.matchAll(/<script[^>]*>([\s\S]*?)<\/script>/g),m=>m[1]).join('\n');
new vm.Script(js); // entire embedded Web UI must parse
const helpers=js.slice(js.indexOf('const speechNames='),js.indexOf('function logDetail('));
const verify=`const assert=require('node:assert/strict');
const e=(seq,ms,msg)=>({sequence:seq,uptime_ms:ms,message:msg,category:'イベント管理'});
const line=(phase,id,parent,type,result,elapsed)=>\`[EVENT] phase=\${phase} event_id=\${id} parent_id=\${parent} type=\${type} result=\${result} elapsed_ms=\${elapsed}\`;
const normal=[e(1,1,line('start',10,0,11,'running',0)),e(2,2,line('start',11,10,12,'running',0)),e(3,3,line('end',11,10,12,'completed',1)),e(4,4,line('stopping',10,0,11,'completed',3)),e(5,5,line('end',10,0,11,'completed',4))];
const g=groupNormalLogs(normal);assert.equal(g.length,1);assert.equal(g[0].events.length,5);assert.equal(g[0].wakeReplyPlayed,true);
const servo=[e(1,100,line('start',1,0,23,'running',0)),e(2,1,line('start',1,0,23,'running',0)),e(3,2,line('end',1,0,23,'completed',1))];
const sg=groupServoLogs(servo);assert.equal(sg.length,2);assert.equal(sg[1].events.length,2);
// A real wake-word group includes the managed conversation and reply, not a duplicate.
const tagged=[e(1,10,line('start',20,0,11,'running',0)),e(2,10,'Wake word detected: hey (state: 3) managed_id=20'),e(3,11,line('start',21,20,12,'running',0)),e(4,12,'[SPEECH] kind=wake_reply phase=queued managed_id=21 transport=local text=よんだ？'),e(5,13,'[SPEECH] kind=wake_reply phase=playback_completed managed_id=21 transport=local'),e(6,14,line('end',21,20,12,'completed',3)),e(7,15,'[SPEECH] kind=wake_reply phase=handoff_to_listening managed_id=21'),e(8,16,'State: speaking -> listening'),e(9,17,'State: listening -> speaking'),e(10,18,'State: speaking -> idle'),e(11,18,line('end',20,0,11,'completed',8))];
const tg=groupNormalLogs(tagged);assert.equal(tg.length,1);assert.equal(tg[0].kind,'conversation');assert.equal(tg[0].turns,1);assert.equal(tg[0].events.length,tagged.length);assert.equal(tg[0].wakeReplyPlayed,true);
const speech=[e(1,1,line('start',30,0,4,'running',0)),e(2,2,'[SPEECH] kind=monologue phase=queued managed_id=30 transport=ws12800'),e(3,3,'[SPEECH] kind=monologue phase=playback_completed managed_id=30 transport=ws12800'),e(4,4,line('end',30,0,4,'completed',3)),e(5,5,line('start',31,0,4,'running',0)),e(6,6,'[SPEECH] kind=monologue phase=queued managed_id=31 transport=ws12800'),e(7,7,'[SPEECH] kind=monologue phase=playback_completed managed_id=31 transport=ws12800'),e(8,8,line('end',31,0,4,'completed',3))];
const sp=groupNormalLogs(speech);assert.equal(sp.length,2);assert.equal(sp[0].events.length,4);assert.equal(sp[1].events.length,4);
assert.equal(managedDetailId('[SPEECH] kind=weather_change phase=subtitle text=hello managed_id=123'),null);
assert.equal(managedDetailId('[SPEECH] kind=weather_change phase=subtitle managed_id=123 text=hello managed_id=999'),'123');
const cache=[e(1,1,line('start',40,0,14,'running',0)),e(2,2,'[WAKE_REPLY] phase=started managed_id=40'),e(3,3,'[WAKE_REPLY] phase=generated managed_id=40 samples=123'),e(4,4,line('end',40,0,14,'completed',3)),e(5,5,line('start',41,0,11,'running',0)),e(6,6,'Wake word detected: hey (state: 3) managed_id=41'),e(7,7,'State: idle -> listening'),e(8,8,'State: listening -> idle'),e(9,9,line('end',41,0,11,'completed',4))];
const cg=groupNormalLogs(cache);assert.equal(cg.length,1);assert.equal(cg[0].cacheGroups[0].events.length,4);assert.equal(cg[0].events.length,5);
const skit=[e(1,1,line('start',50,0,18,'running',0)),e(2,2,'[THEATRE] phase=started managed_id=50 name=あくび'),e(3,3,'[THEATRE] phase=ended managed_id=50 name=あくび'),e(4,4,line('end',50,0,18,'completed',3))];
const sk=groupNormalLogs(skit);assert.equal(sk.length,1);assert.equal(sk[0].label,'あくび');assert.equal(sk[0].events.length,4);
const nap=[e(1,1,'[NAP] phase=scheduled delay_ms=60000'),e(2,2,line('start',60,0,15,'running',0)),e(3,3,'[NAP] phase=draw_won managed_id=60 chance=30'),e(4,4,'[NAP] phase=asleep managed_id=60'),e(5,5,line('end',60,0,15,'completed',3)),e(6,6,'[NAP] phase=woke managed_id=60 cause=timer')];
const ng=groupNormalLogs(nap);assert.equal(ng.length,1);assert.equal(ng[0].events.length,6);assert.equal(ng[0].result,'起床');
// All lifecycle types must retain their own labels in both rows and details.
for(let type=1;type<lifecycleNames.length;type++){
 const record=e(1,1,line('start',1,0,type,'running',0));
 assert.equal(logEntryCategory(record),lifecycleNames[type]);
 const g=groupNormalLogs([record]);
 assert.equal(logGroupCategory(g[0]),lifecycleNames[type]);
 const current={...record,category:lifecycleNames[type]};
 assert.equal(logEntryCategory(current),lifecycleNames[type]);
 const servo={...record,message:record.message.replace('[EVENT]','[SERVO_EVENT]')};
 assert.equal(logEntryCategory(servo),lifecycleNames[type]);
 assert.equal(logGroupCategory(groupServoLogs([servo])[0]),lifecycleNames[type]);
}
assert.equal(logEntryCategory(e(1,1,line('start',1,0,99,'running',0))),'イベント（種類不明）');
assert.equal(logEntryCategory({category:'音声',message:'[TTS_DIAG] example'}),'音声');
// Generated text attaches by exact event ID, not the active legacy row
// or arbitrary metadata-looking content inside the transcript.
const transcript=e(8,15,'[SPEECH] kind=conversation phase=subtitle managed_id=20 text=本文 session=abc managed_id=999');
const childText=e(4,12,'[SPEECH] kind=wake_reply phase=subtitle managed_id=21 text=よんだ？');
const withText=tagged.slice();withText.splice(3,0,childText);withText.splice(8,0,transcript);
withText.forEach((record,i)=>{record.sequence=i+1;record.uptime_ms=i+1;});
const gt=groupNormalLogs(withText);assert.equal(gt.length,1);assert.equal(gt[0].events.length,withText.length);
assert.ok(gt[0].events.includes(transcript)&&gt[0].events.includes(childText));
assert.equal(gt[0].turns,1);assert.equal(managedDetailId(transcript.message),'20');
assert.equal(logGroupCategory(tg[0]),'会話');
assert.equal(logGroupCategory(sk[0]),'小芝居');
// Delayed fault summaries must use the original command, even while another
// managed event is running. No ID is not evidence of ownership.
const fault=(id,type,rev,axis)=>'[SERVO_FAULT] event_id='+id+' type='+type+' rev='+rev+' id='+axis+' op=feedback err=no_reply n=1';
const f1=e(3,103,fault(70,23,10,1));
const f2=e(5,105,fault(71,21,11,2));
const unknown=e(6,106,fault(0,0,0,2));
const legacyFault=e(7,107,'[SERVO_STALL_READ_ERROR] id=2 no_reply=1');
const faultEvents=[e(1,100,line('start',70,0,23,'running',0).replace('[EVENT]','[SERVO_EVENT]')),e(2,101,line('end',70,0,23,'completed',1).replace('[EVENT]','[SERVO_EVENT]')),f1,e(4,104,line('start',71,0,21,'running',0).replace('[EVENT]','[SERVO_EVENT]')),f2,unknown,legacyFault,e(8,108,fault(70,23,10,1)),e(9,109,line('end',71,0,21,'completed',5).replace('[EVENT]','[SERVO_EVENT]'))];
const fg=groupServoLogs(faultEvents);
const idleFault=fg.find(g=>g.events.includes(f1));
const faceFault=fg.find(g=>g.events.includes(f2));
assert.equal(idleFault.label,'ランダム首振り');
assert.equal(idleFault.events.length,4);
assert.equal(faceFault.label,'顔追従');
assert.equal(faceFault.events.length,3);
assert.equal(fg.find(g=>g.events.includes(unknown)).events.length,1);
assert.equal(fg.find(g=>g.events.includes(legacyFault)).events.length,1);
assert.equal(fg.length,4);
const errorOnly=groupServoLogs([e(1,1,fault(80,23,12,1)),e(2,2,fault(80,23,12,2))]);
assert.equal(errorOnly.length,1);assert.equal(errorOnly[0].label,'ランダム首振り');
assert.equal(errorOnly[0].events.length,2);

// A delayed detail from another managed execution must not remain in
// the currently active row or make its own lifecycle disappear.
const mixed=[e(1,1,line('start',90,0,4,'running',0)),e(2,2,'[SPEECH] kind=monologue phase=queued managed_id=90'),e(3,3,'[SPEECH] kind=monologue phase=playback_completed managed_id=90'),e(4,4,line('end',90,0,4,'completed',3)),e(5,5,line('start',91,0,4,'running',0)),e(6,6,'[SPEECH] kind=monologue phase=queued managed_id=91'),e(7,7,'[SPEECH] kind=monologue phase=tts_stop managed_id=90'),e(8,8,'[SPEECH] kind=monologue phase=playback_completed managed_id=91'),e(9,9,line('end',91,0,4,'completed',4))];
const mg=groupNormalLogs(mixed);assert.equal(mg.length,2);
assert.equal(mg.find(x=>x.events.includes(mixed[1])).events.length,5);
assert.equal(mg.find(x=>x.events.includes(mixed[5])).events.length,4);
assert.ok(mg.find(x=>x.events.includes(mixed[1])).events.includes(mixed[6]));
assert.ok(!mg.find(x=>x.events.includes(mixed[5])).events.includes(mixed[6]));
console.log('Web lifecycle grouping tests passed');
`;
vm.runInNewContext(helpers+verify,{require,console});
