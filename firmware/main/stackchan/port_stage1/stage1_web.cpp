#include "../http_request_body.h"
// Local Stage-1 settings page; independent of the Xiaozhi WebSocket.
#include "stage1_web.h"
#include "../controllers/lighting/lighting_controller.h"
#include "event_log.h"
#include "port_stage1.h"
#include "perception_test.h"
#include "voice_settings.h"
#include "voice_client.h"
#include "quiet_mode.h"
#include "environment.h"
#include "sensor_monitor.h"
#include <cmath>
#include "setup_web.h"
#if CONFIG_WAKE_WORD_SWITCHING
#include "wake_model.h"
#endif
#include <stackchan/services/settings/settings_manager.h>
#include <stackchan/config/perception_rate.h>
#include <hal/board/perception_transport_policy.h>
#include <application.h>
#include <stackchan/addons/neon_light/rgb_test.h>
#include "stackchan/wifi/wifi_web.h"
#include <hal/hal.h>
#include <hal/board/stackchan_perception.h>
#include <esp_http_server.h>
#include <esp_log.h>
#include <esp_heap_caps.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <wifi_manager.h>
#include <atomic>
#include <cJSON.h>
#include <cstdio>
#include <cstring>
#include <new>

extern "C" bool stackchan_sd_nvs_backup_pending(void);

namespace stackchan::stage1::web {
namespace {
constexpr const char* TAG = "STAGE1-WEB";


// HTTPD task stack is allocated in PSRAM; retain headroom for lwIP and kernel objects.
constexpr size_t MIN_FREE_INTERNAL = 12000;
constexpr size_t MIN_FREE_PSRAM = 16384;
constexpr size_t MIN_LARGEST_INTERNAL = 5500;

constexpr char PAGE[] = R"STAGE1PAGE(<!doctype html><html lang="ja"><head>
<meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>StackChan 設定</title><style>
:root{font:13px system-ui,sans-serif;color:#252f42;background:#eef1f5;line-height:1.6}
*{box-sizing:border-box}body{margin:0}
.app{display:grid;grid-template-columns:172px minmax(0,1fr);max-width:1080px;min-height:100vh;margin:auto}
.sidebar{position:sticky;top:0;height:100vh;background:#182a46;padding:24px 12px;color:#fff}
.brand{display:block;font-size:18px;font-weight:700;color:white;padding:0 12px 20px}
nav{display:grid;gap:6px}nav a{display:block;color:#dbe6f6;text-decoration:none;padding:11px 14px;border-radius:8px}
nav a:hover,nav a:focus,nav a[aria-current=page]{background:#285bd4;color:#fff}
[hidden]{display:none!important}.range-row{display:flex;gap:12px;align-items:center;flex-wrap:wrap}.range-row input[type=range]{width:100%;max-width:19rem}.range-row button{background:#62738d}.range-item{margin:14px 0}
main{padding:18px;min-width:0}h1{font-size:19px;margin:0 0 12px}h2{font-size:16px;margin:0 0 12px}
p{margin:8px 0}small,.hint{display:block;color:#68758a;font-size:10.5px;line-height:1.7}
.card{background:#fff;border:1px solid #d6dce7;border-radius:8px;padding:14px;margin-bottom:12px}
.fields{display:grid;grid-template-columns:repeat(2,minmax(0,1fr));gap:10px}
label{display:block;margin:0 0 5px;font-weight:500}
input,button{font:inherit}
input[type=time],input[type=number],input[type=text],input[type=password],textarea{display:block;width:100%;max-width:14rem;min-height:30px;border:1px solid #bac5d6;border-radius:7px;background:#fff;color:inherit;padding:5px 8px}
textarea{display:block;resize:vertical;min-height:60px;width:100%;max-width:none}
.check{display:flex;gap:8px;align-items:center;margin:0 0 12px}
input[type=checkbox]{width:16px;height:16px;margin:0}
button{min-height:30px;padding:5px 12px;background:#285bd4;color:white;border:0;border-radius:7px;cursor:pointer}
button:hover{background:#204bb4}button:disabled{opacity:.45;cursor:default}
.danger{background:#9b3540}.danger:hover{background:#7f2b34}
.setup-row{display:flex;align-items:end;gap:10px;flex-wrap:wrap;margin:8px 0 12px}
.setup-row label{flex:1 1 190px;min-width:0}
.setup-row select{display:block;width:100%;max-width:19rem;min-height:30px;border:1px solid #bac5d6;border-radius:7px;background:white;color:inherit;padding:5px 8px}
.setup-ro{display:grid;grid-template-columns:minmax(105px,170px) minmax(0,1fr);gap:7px;margin:7px 0}
.setup-ro b{font-weight:500}.setup-ro span{overflow-wrap:anywhere}
@media(max-width:440px){.setup-ro{grid-template-columns:1fr;gap:0}}
.wifi-network{border:1px solid #d6dce7;border-radius:8px;padding:10px;margin:10px 0}
.wifi-network .wifi-static{margin-top:10px}
.wifi-network select,.wifi-network input[type=password]{display:block;width:100%;max-width:16rem;min-height:30px;border:1px solid #bac5d6;border-radius:7px;padding:5px 8px}
.wifi-network .wifi-action{display:flex;gap:8px;flex-wrap:wrap;margin-top:10px}
.wifi-network .wifi-delete{background:#9b3540}
.buttons{display:flex;flex-wrap:wrap;gap:8px}
.status{min-height:1.6em;white-space:pre-wrap;overflow-wrap:anywhere;color:#465976;margin:8px 0 0}
.save{margin:0 0 16px}.save button{font-weight:600}
.app:has(#faceMonitor:not([hidden])){max-width:none}
.app:has(#faceMonitor:not([hidden])) main{padding:8px}
.face-monitor{container-type:inline-size;font-size:11px;line-height:1.25}
.face-monitor .card{padding:4px 5px;margin:0;border-radius:3px}
.face-monitor h2{font-size:12px;margin:0 0 3px}
.face-monitor small{font-size:10px;line-height:1.2}
.face-monitor button,.face-monitor input[type=number],.face-monitor select{font-size:11px;min-height:20px;padding:1px 4px;border-radius:3px}
.face-monitor .buttons{gap:4px}
.face-monitor .status{margin:3px 0;min-height:0}
.dt-layout{display:grid;grid-template-columns:minmax(0,1fr) 260px;gap:4px;align-items:start}
.dt-side{display:grid;gap:5px;min-width:0}
.dt-top{display:flex;flex-wrap:wrap;align-items:center;gap:2px 7px;margin-bottom:5px!important}
.dt-top h2,.dt-top label{margin:0}
.dt-top label{display:inline-flex;align-items:center;gap:4px}
.dt-top small{flex-basis:100%}
.dt-field{display:grid;grid-template-columns:max-content 44px max-content;gap:1px 4px;align-items:center;justify-content:start;padding:2px 0;border-bottom:1px solid #e6eaf0}
.dt-field label{margin:0;font-size:11px}
.dt-field input[type=number]{width:100%;min-width:0}
.dt-field .dt-info{grid-column:1/-1;max-width:248px;overflow-wrap:anywhere}
.dt-field .dt-current{display:inline;color:#465976}
.dt-side .monitor-fps{gap:2px 4px}
.dt-side .monitor-fps input[type=number]{width:65px}
.dt-side .monitor-fps small{flex-basis:100%}
@container(max-width:600px){.dt-layout{grid-template-columns:minmax(0,1fr)}.face-monitor iframe{height:max(340px,calc(100dvh - 120px))}}

.monitor-fps{display:flex;align-items:center;flex-wrap:wrap;gap:8px 14px}
.monitor-fps label{margin:0}
.monitor-fps select{font:inherit;min-height:30px;padding:4px 8px;border:1px solid #bac5d6;border-radius:7px;background:white;color:inherit}
.monitor-fps .status{margin:0}
.face-monitor iframe{display:block;width:100%;height:max(320px,calc(100dvh - 120px));border:0;border-radius:4px;background:#12171c}
.log-controls{margin-bottom:10px}.log-controls button[aria-pressed=false]{background:#62738d}
.log-scroll{overflow:auto;max-height:65vh;border:1px solid #d6dce7;border-radius:6px}
.log-table{width:100%;border-collapse:collapse;text-align:left}.log-table th,.log-table td{padding:6px 8px;vertical-align:top;border-bottom:1px solid #e6eaf0}
.log-table th{position:sticky;top:0;background:#edf2f8}.log-table td:first-child,.log-table td:nth-child(2){white-space:nowrap}
.log-table td:last-child{width:100%;overflow-wrap:anywhere}
.log-table summary{cursor:pointer;font-weight:600}.log-line{padding:4px 0;margin-left:1em;color:#465976}
.log-line+.log-line{border-top:1px solid #e6eaf0}.log-line time{color:#68758a}
.log-phase{margin:10px 0 3px 1em;color:#314765;font-weight:600}
.log-parent+details{margin:3px 0 0 1em}
@media(max-width:740px){
 .app{display:block}.sidebar{position:static;height:auto;padding:10px 12px}
 .brand{display:inline-block;font-size:16px;padding:3px 10px 8px}
 nav{display:flex;flex-wrap:wrap;gap:4px}nav a{padding:6px 10px}
 main{padding:12px}
}
@media(max-width:440px){.fields{grid-template-columns:1fr}}

/* Compact ordinary settings only; preserve the dedicated face-monitor rules. */
.sidebar{overflow-y:auto}
nav .nav-group{min-width:0}
nav .nav-group summary{cursor:pointer;color:#c6d5eb;font-size:12px;font-weight:600;padding:5px 8px}
nav .nav-group a{padding:5px 9px 5px 16px;margin:1px 0;border-radius:4px}
.app:not(:has(#faceMonitor:not([hidden]))){grid-template-columns:180px minmax(0,1fr)}
.app:not(:has(#faceMonitor:not([hidden]))) .sidebar{padding:12px 8px}
.app:not(:has(#faceMonitor:not([hidden]))) .brand{padding:0 8px 8px;font-size:16px}
.app:not(:has(#faceMonitor:not([hidden]))) main{padding:10px;line-height:1.35}
.app:not(:has(#faceMonitor:not([hidden]))) main h1{font-size:18px;margin:0 0 8px}
.app:not(:has(#faceMonitor:not([hidden]))) main h2{font-size:14px;margin:0 0 6px}
.app:not(:has(#faceMonitor:not([hidden]))) main h3{font-size:13px;margin:6px 0 4px}
.app:not(:has(#faceMonitor:not([hidden]))) main .card{padding:8px 10px;margin-bottom:6px;border-radius:4px}
.app:not(:has(#faceMonitor:not([hidden]))) main .fields{gap:5px 12px}
.app:not(:has(#faceMonitor:not([hidden]))) main label{margin:0 0 4px}
.app:not(:has(#faceMonitor:not([hidden]))) main label:has(>input:is([type=number],[type=time],[type=text],[type=password])),.app:not(:has(#faceMonitor:not([hidden]))) main label:has(>select){display:grid;grid-template-columns:minmax(0,1fr) minmax(70px,10rem);align-items:center;gap:6px}
.app:not(:has(#faceMonitor:not([hidden]))) main :is(input:not([type=range]):not([type=checkbox]),select,button){font:inherit;min-height:28px;padding:3px 7px;border-radius:4px;max-width:100%}
.app:not(:has(#faceMonitor:not([hidden]))) main :is(input:not([type=range]):not([type=checkbox]):not([type=file]),select){border:1px solid #bac5d6;background:#fff;color:inherit}
.app:not(:has(#faceMonitor:not([hidden]))) main textarea{font:inherit;min-height:44px;padding:4px 6px;border-radius:4px}
.app:not(:has(#faceMonitor:not([hidden]))) main :is(.range-item,.setup-row,.setup-ro,.wifi-network,.wifi-static,.wifi-action,.save){margin:5px 0;gap:5px}
.app:not(:has(#faceMonitor:not([hidden]))) main .setup-row label{flex:0 1 26rem}
.app:not(:has(#faceMonitor:not([hidden]))) main .range-row,.app:not(:has(#faceMonitor:not([hidden]))) main .buttons{gap:5px}
.app:not(:has(#faceMonitor:not([hidden]))) main .check{margin:0 0 5px;gap:5px}
.app:not(:has(#faceMonitor:not([hidden]))) main :is(p,.status){margin:4px 0}
.app:not(:has(#faceMonitor:not([hidden]))) main small{font-size:10.5px;line-height:1.4}
.app:not(:has(#faceMonitor:not([hidden]))) main .log-table :is(th,td){padding:3px 5px}
.app:not(:has(#faceMonitor:not([hidden]))) main .log-controls{margin-bottom:5px}
.record-tools{display:flex;align-items:center;flex-wrap:wrap;gap:5px}
.record-tools label{display:flex!important;align-items:center;gap:6px;margin:0!important}
.record-tools progress{width:8rem;height:10px}
@media(max-width:740px){nav .nav-group{flex:1 1 130px}nav .nav-group a{padding:4px 8px}.app:not(:has(#faceMonitor:not([hidden]))) main{padding:8px}}
@media(max-width:440px){.app:not(:has(#faceMonitor:not([hidden]))) main label:has(>input:is([type=number],[type=time],[type=text],[type=password])),.app:not(:has(#faceMonitor:not([hidden]))) main label:has(>select){grid-template-columns:1fr;gap:2px}}
</style></head><body>
<div class="app"><aside class="sidebar"><strong class="brand">StackChan</strong>
<nav aria-label="設定メニュー">
<details class="nav-group" open><summary>日常・生活</summary><a href="#daily" data-page="daily">日常・睡眠</a><a href="#quiet" data-page="quiet">お黙りモード</a><a href="#environment" data-page="environment">天気・位置情報</a></details>
<details class="nav-group"><summary>音声・会話</summary><a href="#conversation" data-page="conversation">音声入力</a><a href="#audio-output" data-page="audio-output">音声出力</a><a href="#wakeword" data-page="wakeword">ウェイクワード</a><a href="#voice" data-page="voice">会話・返事</a><a href="#spontaneous" data-page="spontaneous">自発的な発話</a></details>
<details class="nav-group"><summary>センサー・検知</summary><a href="#face-monitor" data-page="face-monitor">顔追従モニター</a><a href="#sensors" data-page="sensors">照度・カメラ</a></details>
<details class="nav-group"><summary>テスト・診断</summary><a href="#actions" data-page="actions">サーボ・LEDテスト</a><a href="#logs" data-page="logs">動作履歴・ログ</a></details>
<details class="nav-group"><summary>システム</summary><a href="#wifi" data-page="wifi">ネットワーク</a><a href="#device" data-page="device">デバイス・AI</a><a href="#deviceInfo" data-page="deviceInfo">端末情報</a></details>
</nav></aside><main>
<h1 id="pageTitle">日常・睡眠</h1>
<div class="settings-page" data-settings-page="daily">
<form id="settings">
<section id="daily" class="card"><h2>起床・就寝</h2>
<div class="fields">
<label>起床時刻<input name="wake" type="time" required></label>
<label>就寝時刻<input name="sleep" type="time" required></label>
</div></section>
<section id="theatre" class="card"><h2>待機中の小芝居</h2>
<label class="check"><input name="theatre" type="checkbox"> 小芝居を有効にする</label>
<div class="fields">
<label>無操作時間・最短（秒）<input name="theatreMin" type="number" min="10" max="3600" step="10" required></label>
<label>無操作時間・最長（秒）<input name="theatreMax" type="number" min="10" max="3600" step="10" required></label>
</div><small>7種類の短い無音演出。会話中は行いません。</small></section>
<section id="nap" class="card"><h2>昼寝</h2>
<label class="check"><input name="naps" type="checkbox"> 昼寝を有効にする</label>
<div class="fields">
<label>昼寝する確率（％）<input name="chance" type="number" min="0" max="100" step="5" required></label>
<div></div>
<label>抽選まで・最短（分）<input name="napIdleMin" type="number" min="1" max="1440" required></label>
<label>抽選まで・最長（分）<input name="napIdleMax" type="number" min="1" max="1440" required></label>
<label>継続時間・最短（分）<input name="napSleepMin" type="number" min="1" max="1440" required></label>
<label>継続時間・最長（分）<input name="napSleepMax" type="number" min="1" max="1440" required></label>
</div><small>昼寝当選後、眠気・あくびを経て就寝。夢の絵を表示します。</small></section>
<div class="save"><button type="submit">保存して反映</button>
<p id="status" class="status" role="status">読み込み中…</p></div>
</form></div>
<form id="voiceSettings" novalidate>
<div class="settings-page" data-settings-page="voice" hidden>
<section id="voice" class="card"><h2>Gemini Live発話・文言（既存WebSocket 12800）</h2>
<small>音声は既存の会話サーバーと接続設定を共有します。別の発話用サーバー・ポート設定は不要です。</small></section>
<section class="card"><h2>呼びかけへの返事</h2>
<label>通常のウェイクワード受信時<textarea name="wake_reply" rows="2"></textarea></label>
<small>最大128バイト。空欄は返事なし。文言を変更して音声設定を保存すると音源を作成します。会話中などは終了まで保留し、作成完了後すぐに使用できます。SDへの保存は空き時間に行います。作成失敗・中断時は設定を再保存してください。</small><p id="wakeReplyStatus" class="status" role="status">音源状態を確認中…</p></section>
<section class="card"><h2>さっきの話のひと言</h2>
<label>発生率（%）<input name="conversation_remark_percent" type="number" min="0" max="100" step="1" value="5" required></label>
<small>通常会話終了後45～75秒で1回抽選します。0%で無効、100%で発話条件を満たす場合に毎回発生。独り言無効・お黙りモード中は発生しません。</small>
</section>
<div class="save voice-save"><button type="submit">音声設定を保存</button><p id="voiceStatus" class="status" role="status">読み込み中…</p></div>
</div>
<div class="settings-page" data-settings-page="spontaneous" hidden>
<section class="card"><h2>朝・夜の文言</h2><div class="fields">
<label>朝の定時起床<textarea name="morning" rows="2"></textarea></label>
<label>夜の就寝案内<textarea name="bedtime" rows="2"></textarea></label>
</div><small>各512バイトまで。空欄は発話しません。</small></section>
<section class="card"><h2>昼寝から起きたとき</h2><div class="fields">
<label>パッド・スクリーンタッチ<textarea name="touch" rows="2"></textarea></label>
<label>ウェイクワード<textarea name="wake_word" rows="2"></textarea></label>
<label>タイマー<textarea name="timer" rows="2"></textarea></label>
</div><small>起床理由ごとの文言（各512バイト）。空欄は省略します。</small></section>
<section class="card"><h2>昼寝中のいびき・寝言</h2>
<label>いびきの文言<textarea name="snore" rows="2"></textarea></label>
<div class="fields">
<label>いびき最短間隔（秒）<input name="snore_min" type="number" min="1" max="3600" required></label>
<label>いびき最長間隔（秒）<input name="snore_max" type="number" min="1" max="3600" required></label>
</div>
<label>寝言用のGemini Liveへの指示<textarea name="sleep_talk_prompt" rows="3"></textarea></label>
<div class="fields">
<label>寝言最短間隔（秒）<input name="talk_min" type="number" min="1" max="3600" required></label>
<label>寝言最長間隔（秒）<input name="talk_max" type="number" min="1" max="3600" required></label>
</div><small>各256バイトまで。夜間は発声せず、昼寝中だけ使用します。</small>
</section>
<section class="card"><h2>独り言</h2>
<label class="check"><input name="monologue_enabled" type="checkbox"> 起床中の独り言を有効にする</label>
<label>独り言への指示<textarea name="monologue_prompt" rows="3"></textarea></label>
<div class="fields">
<label>最短間隔（分）<input name="monologue_min" type="number" min="1" max="1440" required></label>
<label>最長間隔（分）<input name="monologue_max" type="number" min="1" max="1440" required></label>
</div><small>起床・待機中だけ、既存のAIサーバーへ生成を依頼します。会話・睡眠・静音中は開始しません。</small>
<div class="buttons"><button type="button" id="testMonologue">独り言を今すぐテスト</button></div>
<p id="testMonologueStatus" class="status" role="status">待機中</p>
</section>
<div class="save voice-save"><button type="submit">音声設定を保存</button></div>
</div></form>
<div class="settings-page" data-settings-page="audio-output" hidden>
<section class="card"><h2>スピーカー音量</h2><div id="setupAudioFields"></div><small>本体SETUPと共通の保存値です。</small></section>
<section class="card"><h2>口パク大きさ</h2>
<label for="mouthPercent">PCM連動の口の開き具合 <output id="mouthValue">100%</output></label>
<input name="mouth_percent" form="voiceSettings" id="mouthPercent" type="range" min="30" max="100" step="1" value="100" style="width:100%;max-width:19rem">
<small>S3と同じ30〜100%。確定時にNVSへ保存、既存SDバックアップにも反映します。</small>
<p id="mouthStatus" class="status" role="status"></p></section>
<section class="card"><h2>音声テスト（AIサーバー 12800）</h2>
<label for="testSpeechText">読み上げる文章</label><textarea id="testSpeechText" rows="2" placeholder="テスト発話の文章"></textarea>
<div class="buttons"><button type="button" id="testSpeech">読み上げテスト</button></div>
<small>12800の既存Gemini Live音声・字幕経路を使用。通常会話中は開始しません。</small>
<p id="testSpeechStatus" class="status" role="status">待機中</p></section>
</div>
<div class="settings-page" data-settings-page="wakeword" hidden>
<section class="card"><h2>ウェイクワード感度</h2>
<label class="check"><input id="wakeThresholdDefault" type="checkbox" checked disabled>モデル標準値を使用</label>
<label for="wakeThreshold">検出閾値 <output id="wakeThresholdValue">0.55</output></label>
<input id="wakeThreshold" type="range" min="40" max="90" step="1" value="55" disabled style="width:100%;max-width:19rem">
<small>左（0.40）：高感度／右（0.90）：低感度。低いほど反応しやすくなりますが、誤検出も増える場合があります。</small>
<div class="buttons"><button id="wakeThresholdSave" type="button" disabled>感度を保存</button></div>
<p id="wakeThresholdStatus" class="status" role="status">読み込み中…</p>
<small>保存後、次のウェイクワード待受処理で適用します。再起動は不要です。標準値に戻すこともできます。microWakeWord選択時は標準値=0.60として使います。</small>
</section>
<section class="card"><h2>ウェイクワードモデル</h2>
<label for="wakeModel">使用モデル</label>
<select id="wakeModel" disabled>
<option value="wn9l_histackchan_tts3">Hi StackChan（WakeNet）</option>
<option value="wn9_hiesp">Hi ESP（WakeNet）</option>
<option value="wn9l_ja_konnichihaesp_tts3">こんにちはESP（WakeNet）</option>
<option value="micro_wake_word">自作モデル（microWakeWord）</option>
</select>
<small>WakeNet同士の切り替えは再起動後に反映します。自作モデルとの切り替えは即時反映します。失敗時はWakeNetで待受を続けます。</small>
<div class="buttons"><button id="wakeModelSave" type="button" disabled>モデルを保存</button></div>
<p id="wakeModelStatus" class="status" role="status">読み込み中…</p>
<div id="microFields" hidden>
<label for="microName">呼びかけ名称</label><input id="microName" type="text" maxlength="63" placeholder="スタックちゃん">
<label for="microFile">モデルファイル（.tflite、120KiB以内）</label><input id="microFile" type="file" accept=".tflite">
<div class="buttons"><button id="microUpload" type="button">検証して登録</button></div>
<p id="microInfo" class="status" role="status"></p>
</div>
</section>
<section id="microDiagnostics" class="card" hidden>
<h2>自作ウェイクワード診断（1秒更新）</h2>
<p id="microDiagnosticText" class="status">読み込み中…</p>
<div class="buttons"><button id="microWavDownload" type="button" disabled>検出音声WAV取得（直近2秒）</button></div>
<p id="microWavStatus" class="status"></p>
<small>呼びかけ直後に取得してください。検出器が実際に消費した16kHz・16bit・モノラルPCMです。待受停止中は最後の音声を保持し、長い入力中断後は新しい区間を記録します。録音はRAM内のみ。</small>
<small>入力音量は検出器に渡されたPCMブロックのRMS。ピーク・検出回数・リセット回数はモデル読込後の累積値。全期間の平均最大値と待受準備完了後の平均最大値を区別します。</small>
</section>
<section class="card"><h2>学習用録音</h2>
<div class="record-tools"><label>録音時間<select id="recordSeconds"><option value="5">5秒</option><option value="10">10秒</option><option value="30" selected>30秒</option><option value="60">60秒</option></select></label>
<button id="recordStart" type="button" disabled>録音開始</button><button id="recordStop" type="button" disabled>停止</button>
<button id="recordDownload" type="button" disabled>WAV保存</button><button id="recordDiscard" type="button" disabled>破棄</button>
<progress id="recordProgress" max="1" value="0"></progress><output id="recordTime">0.0 / 0.0 秒</output></div>
<p id="recordStatus" class="status" role="status">読み込み中…</p>
<small>自作モデルの待受PCM（16kHz・16bit・モノラル）をRAMに録音します。録音中のみウェイクワードによる会話起動を抑止します。サーボ動作と画面移動は通常どおり。待受入力が途切れた場合は途中まで保存します。新しい録音で前回分を上書きし、WAV保存成功後はRAMを解放します。</small>
</section>
</div>
<div class="settings-page" data-settings-page="conversation" hidden>
<section id="conversation" class="card"><h2>会話時の音声入力設定</h2>
<small>会話でAIサーバーへ送る音声を調整します。ウェイクワードの閾値・DOA・マイクのハードウェアゲインは変更しません。</small>
<div class="range-item"><label for="convGain">マイク入力ゲイン（デジタル） <output id="convGainValue">0 dB</output></label>
<div class="range-row"><input id="convGain" type="range" min="-12" max="12" step="1" value="0" disabled><button type="button" data-conv-reset="gain" disabled>初期値に戻す</button></div>
<small>−12～＋12 dB。会話送信用のPCMを増幅・減衰します。上げすぎるとノイズや音割れが発生します。初期値：0 dB（従来どおり）。</small></div>
<div class="range-item"><label for="convVad">VAD感度（Gemini Liveの発話開始検知） <output id="convVadValue">—</output></label>
<div class="range-row"><input id="convVad" type="range" min="0" max="2" step="1" value="1" disabled><button type="button" data-conv-reset="vad" disabled>初期値に戻す</button></div>
<small id="convVadHint">左：低／中央：標準／右：高。初期値：標準（Geminiの既定値）。</small>
<small>小さな声で発話開始を検出しにくい場合は高を試してください。環境音にも反応しやすくなる場合があります。次回のGemini Live接続から適用。本体再起動は不要です。端末VAD・発話終了判定は変更しません。</small></div>
<div class="range-item"><label for="convAgc">AGC強度（自動ゲイン制御） <output id="convAgcValue">OFF</output></label>
<div class="range-row"><input id="convAgc" type="range" min="0" max="4" step="1" value="0" disabled><button type="button" data-conv-reset="agc" disabled>初期値に戻す</button></div>
<small>0（OFF）～4（最大＋12 dB）。小さな声を自動増幅します。強くすると環境音も増幅される場合があります。初期値：OFF。</small></div>
<div class="buttons"><button id="convSave" type="button" disabled>音声入力設定を保存</button><button id="convReset" type="button" disabled>すべて初期値に戻す</button></div>
<p id="convStatus" class="status" role="status">読み込み中…</p>
<small>ゲイン・AGCは次の送信音声から適用。初期値復元も保存ボタンで確定します。NVS・既存SDバックアップに保存します。</small></section>
</div>
<div class="settings-page" data-settings-page="quiet" hidden>
<section id="quiet" class="card"><h2>お黙りモード</h2>
<p id="quietStatus" class="status" role="status">状態を読み込み中…</p>
<div class="buttons"><button type="button" class="danger" id="quietCancel" disabled>今回のお黙りモードを解除</button></div>
<small>独り言・いびき・寝言・昼寝からの自動起床時の発話・夢の感想を停止します。起床・就寝時の挨拶、ウェイクワード、手動会話、Webテスト、無音の小芝居は従来どおり。待受中は口に白いテープを表示します。</small>
<h3>今から静かにする</h3>
<div class="setup-row"><label>時間（分）<input id="quietMinutes" type="number" min="1" max="1440" value="30"></label>
<button type="button" id="quietApply" disabled>この時間だけ静かにする</button></div>
<small>1～1440分。時間を省略した「静かにして」「黙って」は30分。</small>
<h3>指定時刻まで</h3>
<div class="setup-row"><label>終了時刻<input id="quietUntil" type="time" value="15:00"></label>
<button type="button" id="quietApplyUntil" disabled>この時刻まで静かにする</button></div>
<small>すでに過ぎた時刻は翌日まで。</small>
<h3>時間帯の予約</h3>
<label class="check"><input id="quietEnabled" type="checkbox">時間帯の予約を使用</label>
<label class="check"><input id="quietDaily" type="checkbox" checked>毎日繰り返す</label>
<div class="fields"><label>開始時刻<input id="quietStart" type="time" value="12:00"></label>
<label>終了時刻<input id="quietEnd" type="time" value="13:00"></label></div>
<div class="buttons"><button type="button" id="quietSave" disabled>保存して反映</button></div>
<small>日をまたぐ予約に対応。毎日をオフにすると次の該当時間帯の一回だけ。今回だけ解除しても翌日の予約は維持します。一時指定と予約が重なる場合は遅い終了時刻まで有効です。再起動後も保存設定を使用します。</small>
<p id="quietActionStatus" class="status" role="status"></p>
</section>
</div>
<div class="settings-page" data-settings-page="environment" hidden>
<section id="environment" class="card"><h2>天気・位置情報</h2>
<p id="environmentInfo" class="status">位置情報を読み込み中…</p>
<div class="fields">
<label>地域の表示名（任意）<input id="environmentRegion" type="text" maxlength="127" autocomplete="off" placeholder="例：東京都 千代田区"></label>
<label>OpenWeatherMap APIキー<input id="environmentKey" type="password" maxlength="128" autocomplete="new-password" placeholder="変更する場合のみ入力"></label>
</div>
<label class="check"><input id="environmentClearKey" type="checkbox">登録済みAPIキーを削除する</label>
<div class="buttons"><button type="button" id="environmentSave" disabled>保存して取得</button><button type="button" id="environmentReload">状態を再読込</button></div>
<p id="environmentStatus" class="status" role="status">読み込み中…</p>
<small>接続元IPから地域を推定し、OpenWeatherMapの現在天気を取得します。APIキーは画面へ返さずNVSに保存し、SDのconfig.jsonへ非同期バックアップします。バックアップにはAPIキーも含まれるため、SDカードの取り扱いに注意してください。天気は約10分、位置は約1時間ごとに、会話していないときだけ更新します。取得から30分を超えた天気は装飾に使いません。</small>
</section>
</div>
<div class="settings-page" data-settings-page="actions" hidden>
<section id="actions" class="card"><h2>サーボアクションの実機テスト</h2>
<small>現在位置から相対的に動作します。うなずき・首振りは開始位置へ戻り、ほかの動作は終了位置を維持します。可動域は自動で制限します。</small>
<div id="servoActions" class="buttons">
<button type="button" data-action="nod">うなずく</button>
<button type="button" data-action="shake_head">首を横に振る</button>
<button type="button" data-action="tilt_head">首を傾ける</button>
<button type="button" data-action="happy_move">喜ぶ</button>
<button type="button" data-action="surprise_move">驚く</button>
<button type="button" data-action="shy_move">照れる</button>
</div><p id="actionStatus" class="status" role="status">待機中</p></section>
<section class="card"><h2>ハードウェア・診断</h2>
<p>サーボの動作確認は上の実機テストから実行できます。
マイク・Wi-Fi接続テストは本体のSETUPアプリで行えます。</p>
<h3>RGB LEDの実機テスト</h3>
<small>本体SETUPと同じ左右のLEDを点灯します。会話・発話・睡眠・自動演出中は実行できません。ランダム点灯は12個が別々の色へ滑らかに変化します。会話・睡眠中は一時停止し、待機中に再開します。終了時は消灯を選んでください。設定は保存しません。</small>
<div id="rgbActions" class="buttons">
<button type="button" data-rgb="Red" style="background:#ed3333">赤</button>
<button type="button" data-rgb="Green" style="background:#24b64b">緑</button>
<button type="button" data-rgb="Blue" style="background:#285bd4">青</button>
<button type="button" data-rgb="Yellow" style="background:#f6d633;color:#242424">黄</button>
<button type="button" data-rgb="Cyan" style="background:#25d5df;color:#242424">シアン</button>
<button type="button" data-rgb="Magenta" style="background:#d633bb">マゼンタ</button>
<button type="button" data-rgb="White" style="background:#fff;color:#242424;border:1px solid #bac5d6">白</button>
<button type="button" data-rgb="Random" style="background:#6355bb">ランダム点灯</button>
<button type="button" data-rgb="Off" style="background:#303030">消灯</button>
</div><p id="rgbStatus" class="status" role="status">待機中</p></section>
</div>
<div class="settings-page face-monitor" id="faceMonitor" data-settings-page="face-monitor" hidden>
<section class="card dt-top" id="detectionTest">
<h2>検知テスト</h2>
<label><input id="dtBody" type="checkbox" checked> 身体検知</label>
<label><input id="dtFace" type="checkbox" checked> 顔検知</label>
<label><input id="dtGaze" type="checkbox" checked> 目線検知</label>
<div class="buttons"><button id="dtStart" type="button">開始</button><button id="dtStop" type="button">停止</button></div>
<span id="dtStatus" class="status" role="status">読み込み中…</span>
<small>AI待機中のみ開始。会話・自動動作・探索旋回・DOAを停止。複数選択可。目線には内部顔検出が必要。顔・身体ともOFFの場合は追従しません。</small>
</section>
<div class="dt-layout">
<div id="faceMonitorFrame"></div>
<div class="dt-side" id="dtControls">
<section class="card">
<h2>検知パラメータ</h2>
<div id="dtFields"></div>
<div class="buttons"><button id="dtApply" type="button">テスト設定を適用・保存</button><button id="dtReset" type="button">全項目を初期値に</button><button id="dtStatsReset" type="button" disabled>集計をリセット</button></div>
<div class="buttons"><button id="dtSaveNormal" type="button">通常設定として保存</button><button id="dtLoadNormal" type="button">通常設定を読み込む</button></div>
<span id="dtSaveStatus" class="status" role="status"></span>
<small>テスト開始・適用でテスト値を本体に保存し、次回復元します。通常設定として保存すると、入力中の8項目をサーバーに端末別（MAC）で保存し、この端末の通常検知・追従だけに反映します。検知対象のON/OFFはテスト専用です。適用で集計をリセット。画面を離れるとテストを停止します。</small>
</section>
<section class="card monitor-fps" aria-label="映像フレームレート設定">
<label for="monitorFps">最大フレームレート</label><select id="monitorFps" disabled></select>
<button id="monitorFpsSave" type="button" disabled>適用・保存</button>
<span id="monitorFpsStatus" class="status" role="status">読み込み中…</span>
<small>画像取得・送信の上限です。実際のFPSはカメラ・通信・検知速度によって変わります。</small>
</section>
<section class="card monitor-fps" aria-label="映像転送設定">
<span>映像転送方式：MJPEG（RTP/UDP）</span>
<label for="monitorQuality">JPEG品質</label><input id="monitorQuality" type="number" min="1" max="100" step="1" value="75" disabled>
<button id="monitorCodecSave" type="button" disabled>適用・保存</button>
<span id="monitorCodecStatus" class="status" role="status">読み込み中…</span>
<small>解像度は照度・カメラ設定に従います。</small>
</section>
</div></div>
</div>
<div class="settings-page" data-settings-page="sensors" hidden>
<section class="card"><h2>LTR553・GC0308 モニター</h2>
<p id="sensorLive" class="status" style="white-space:pre-wrap">読み込み中…</p>
<small>保存済みのLTR553測定・GC0308監視がONの項目のみ約5秒間隔で更新します。両方OFFの場合は自動更新を停止します。カメラ使用中は採取を見送ります。未取得・無効値は「—」。人物検知は直近結果であり同一画像の計測値ではありません。</small>
</section>
<form id="sensorSettings_ltr" class="card"><h2>LTR553（照度・近接）</h2><label class="check"><input id="sensor_ltr_enabled" type="checkbox">LTR553測定</label>
<label>照度ゲイン<select id="sensor_als_gain"><option value="1">1</option><option value="2">2</option><option value="4">4</option><option value="8">8</option><option value="48">48</option><option value="96">96</option></select></label>
<label>積分時間（ms）<select id="sensor_als_ms"><option value="50">50</option><option value="100">100</option><option value="150">150</option><option value="200">200</option><option value="250">250</option><option value="300">300</option><option value="350">350</option><option value="400">400</option></select></label>
<label>近接判定しきい値（raw）<input id="sensor_proximity_threshold" type="number" min="0" max="2047" step="1" required></label>
<small>luxは未校正の推定値。近接しきい値は監視上の判定にのみ使用し、動作は変更しません。</small>
<div class="buttons"><button id="sensorSave_ltr" type="submit" disabled>照度・近接設定を保存</button><button id="sensorReload_ltr" type="button" disabled>再読込</button></div>
<p id="sensorStatus_ltr" class="status" role="status">読み込み中…</p>
</form>
<form id="sensorSettings_camera" class="card"><h2>GC0308（カメラ）</h2><label class="check"><input id="sensor_camera_monitor" type="checkbox">GC0308監視</label>
<label>解像度（待機中に反映）<select id="sensor_resolution"><option value="0">ドライバー標準</option><option value="320">QVGA 320×240</option><option value="640">VGA 640×480</option></select></label>
<label class="check"><input id="sensor_auto_exposure" type="checkbox">自動露出（AEC）</label>
<label>手動露出（lines、AEC OFF時のみ）<input id="sensor_exposure_lines" type="number" min="1" max="4095" step="1" required></label>
<label class="check"><input id="sensor_camera_override" type="checkbox">輝度・ゲインの個別設定（OFFで標準値に復元）</label>
<label>目標輝度（raw）<input id="sensor_target_y" type="number" min="0" max="255" step="1" required></label>
<label>グローバルゲイン（raw、16=1倍）<input id="sensor_global_gain" type="number" min="1" max="63" step="1" required></label>
<label>プリゲイン上限（raw）<input id="sensor_pre_limit" type="number" min="0" max="255" step="1" required></label>
<label>ポストゲイン上限（raw）<input id="sensor_post_limit" type="number" min="0" max="255" step="1" required></label>
<small>解像度とカメラ設定は保存後、待機中に反映します（本体再起動不要）。会話中やカメラ使用中は保留します。対応形式がビルドに必要です。AECは輝度・ゲインの個別設定とは独立しています。長い手動露出はFPS低下やブレの原因になります。照度による自動補正は行いません。</small>
<div class="buttons"><button type="button" id="sensorUseCurrent">現在のカメラ値を入力欄へコピー</button></div>
<div class="buttons"><button id="sensorSave_camera" type="submit" disabled>カメラ設定を保存</button><button id="sensorReload_camera" type="button" disabled>再読込</button></div>
<p id="sensorStatus_camera" class="status" role="status">読み込み中…</p>
</form>
</div>
<div class="settings-page" id="logPage" data-settings-page="logs" hidden>
<form id="sensorSettings_log" class="card"><h2>ログ採取</h2><label class="check"><input id="sensor_log_enabled" type="checkbox">サーボログへ記録</label>
<label>記録間隔（秒）<input id="sensor_log_seconds" type="number" min="10" max="3600" step="1" required></label>
<small>通常ログには記録しません。サーボログ／SD履歴へ保存します。</small>
<div class="buttons"><button id="sensorSave_log" type="submit" disabled>ログ設定を保存</button><button id="sensorReload_log" type="button" disabled>再読込</button></div>
<p id="sensorStatus_log" class="status" role="status">読み込み中…</p>
</form>
<section class="card">
<div class="buttons log-controls" role="group" aria-label="ログの種類">
<button type="button" data-log-group="events" aria-pressed="true">通常ログ</button><button type="button" data-log-group="servo" aria-pressed="false">サーボログ</button>
<button type="button" id="logRefresh">更新</button><button type="button" id="logDownload">SD履歴をダウンロード</button>
</div>
<small>起動後の通常ログ・サーボログをそれぞれ直近最大1000件からまとめて、新しい順に表示します。メモリ診断はWeb表示に含めず、SD履歴にのみ保存します。SDにはそれぞれ最大1万件を保存します。発話文（受信）もイベント内に記録します。実際に再生された範囲は終了結果・音声診断と合わせて確認してください。ダウンロードには発話本文が含まれます。ダウンロードは発話・会話が終わってから実行してください。</small>
<p id="logStorage" class="status" role="status"></p>
<div id="logScroll" class="log-scroll" tabindex="0" role="region" aria-label="動作履歴の一覧"><table class="log-table">
<thead><tr><th scope="col">日時</th><th scope="col">分類</th><th scope="col">内容</th></tr></thead><tbody id="logEntries"></tbody>
</table></div><p id="logStatus" class="status" role="status"></p>
</section></div>
<div class="settings-page" data-settings-page="wifi" hidden>
<section id="wifi" class="card"><h2>Wi-Fi接続設定</h2>
<p id="wifiCurrent" class="status">接続情報を読み込み中…</p>
<small>SSIDごとにDHCP／固定IPを選択。既存パスワードは表示しません。空欄では変更されません。
新しいSSIDを登録しても旧SSIDは復旧用に残ります。現在接続中のSSIDと最後の1件は削除できません。</small>
<div id="wifiNetworks"></div>
<div class="buttons"><button type="button" id="wifiAdd">SSIDを追加</button>
<button type="button" id="wifiReload">再読み込み</button></div>
<p id="wifiStatus" class="status" role="status">読み込み中…</p>
<small>保存先はNVS、SDバックアップは既存の非同期処理で反映します。
接続中のSSIDを保存した場合はWi-Fiを再接続します。
Webとの接続が切れた場合は新しいIPアドレスから開き直してください。</small>
</section>
<section class="card"><h2>接続先AIサーバー</h2>
<div class="setup-row"><label>サーバーURL
<input id="setupServerUrl" type="url" maxlength="192" autocomplete="off"
 placeholder="http://192.168.1.254:12800" required></label>
<button id="setupServerSave" type="button" disabled>保存</button></div>
<small>サーバーの基底URLを指定します。保存時にOTA設定URLと会話WebSocket URLを同じ接続先へ更新します。
パスは入力せず、例のようにスキーム・ホスト・ポートだけを指定してください。認証トークンは変更しません。
反映には本体の再起動が必要です。</small>
<p id="setupServerStatus" class="status"></p>
</section>
</div>
<div class="settings-page" data-settings-page="device" hidden>
<section id="device" class="card"><h2>デバイス設定</h2>
<div id="setupDeviceFields"></div>
<small>明るさは本体と同じ値を保存して反映します。音量は「音声出力」にあります。タイムゾーンも本体SETUPと同じ選択肢です。</small></section>
<section id="chargeSetup" class="card"><h2>バッテリー充電保護</h2>
<div class="setup-row"><label>充電保護 <select id="chargeEnabled" disabled><option value="true">有効</option><option value="false">無効</option></select></label></div>
<div class="setup-row"><label>充電再開（%） <input id="chargeLow" type="number" min="10" max="95" step="1" value="30" disabled></label></div>
<div class="setup-row"><label>充電停止（%） <input id="chargeHigh" type="number" min="15" max="100" step="1" value="80" disabled></label></div>
<div class="buttons"><button id="chargeSave" type="button" disabled>保存</button><button id="chargeReload" type="button">再読み込み</button></div>
<p id="chargeStatus" class="status" role="status">読み込み中…</p>
<small>上下限の差は5%以上。USB給電は維持し、強制放電は行いません。無効にすると通常充電に戻ります。残量を30秒ごとに確認し、設定変更は次の有効な電源監視で反映します。</small></section>
<section id="aiSetup" class="card"><h2>AI設定</h2>
<div id="setupAiFields"></div>
<small>本体SETUPの「General」と共通の設定値です。保存後は次回の本体起動時に確実に適用されます。</small></section>
<section class="card" id="geminiProfile"><h2>Gemini Live デバイス別モデル・音声</h2>
<div class="setup-ro"><b>Device-Id</b><span id="profileDeviceId">取得中…</span></div>
<small>この端末のAI-Serverプロファイルだけを変更します。Gemini APIキーはサーバー側の共通設定を使います。</small>
<div class="setup-row"><label>AI-Server 管理画面URL<input id="profileUrl" type="url" maxlength="512" autocomplete="off" placeholder="https://ai-server.example/"></label></div>
<small>通常の管理画面URLを指定してください（会話・OTA URLとは別です）。HTTPSを推奨します。URLだけをこのブラウザーに記憶します。</small>
<div class="setup-row"><label>管理用Settings token<input id="profileToken" type="password" maxlength="512" autocomplete="off"></label><button id="profileLoad" type="button" disabled>モデル・音声を取得</button></div>
<small>端末接続トークンとは別です。管理用トークンは本体・ブラウザーの永続ストレージに保存しません。</small>
<div class="setup-row"><label>Gemini Live モデル<select id="profileModel" disabled><option value="">共通設定に従う</option></select></label></div>
<div class="setup-row"><label>音声（女声・男声）<select id="profileVoice" disabled><option value="">共通設定に従う</option></select></label></div>
<small id="profileVoiceDetail" aria-live="polite"></small><small id="profileCatalogStatus" role="status"></small>
<div class="buttons"><button id="profileSave" type="button" disabled>AI-Serverへ保存</button></div>
<p id="profileState" class="status" role="status">管理画面URLとSettings tokenを入力して読み込んでください。</p>
</section>
<section id="appsSetup" class="card"><h2>アプリの表示・非表示</h2>
<div id="setupAppFields"></div>
<small>ランチャーのアイコン表示だけを変更します。AI自動起動とは別設定です。SETUPは非表示になりません。</small></section>
</div>
<div class="settings-page" data-settings-page="deviceInfo" hidden>
<section id="deviceInfo" class="card"><h2>端末情報（閲覧のみ）</h2>
<div id="setupInfoRows"></div>
<small>ファームウェア・MACアドレス・バッテリー情報を表示します。</small>
</section>
</div>
<section id="setupSharedStatus" class="card" hidden><h2>本体SETUPの読込・保存状態</h2>
<div class="buttons"><button id="setupReload" type="button">設定を再読み込み</button></div>
<p id="setupStatus" class="status" role="status">読み込み中…</p>
<small>NVSへの保存とSDバックアップの完了は別々です。SD同期が保留の場合はその状態を表示します。</small>
</section>
</main></div>
<script>
const pageLinks=[...document.querySelectorAll('nav a[data-page]')];
const pages=[...document.querySelectorAll('[data-settings-page]')];
const pageAliases={theatre:'daily',nap:'daily',aiSetup:'device',appsSetup:'device'};
const pageTitle=document.getElementById('pageTitle');
const faceMonitorFrame=document.getElementById('faceMonitorFrame');
const monitorFps=document.getElementById('monitorFps');
const monitorFpsSave=document.getElementById('monitorFpsSave');
const monitorFpsStatus=document.getElementById('monitorFpsStatus');
let monitorFpsBusy=false;
async function monitorFpsRequest(save){
 if(monitorFpsBusy)return;
 monitorFpsBusy=true;monitorFps.disabled=true;monitorFpsSave.disabled=true;
 let usable=monitorFps.options.length>0;
 try{
  const res=await fetch('/api/stage1/perception',save?{
   method:'POST',headers:{'Content-Type':'application/json'},
   body:JSON.stringify({fps:Number(monitorFps.value)})
  }:{cache:'no-store'});
  if(!res.ok)throw Error('HTTP '+res.status);
  const c=await res.json();
  if(!Number.isInteger(c.min_fps)||!Number.isInteger(c.max_fps)||!Number.isInteger(c.fps)||
     c.min_fps<1||c.max_fps>120||c.fps<c.min_fps||c.fps>c.max_fps)throw Error('invalid FPS');
  monitorFps.replaceChildren();
  for(let n=c.min_fps;n<=c.max_fps;n++){
   const o=document.createElement('option');o.value=String(n);o.textContent=n+' fps';monitorFps.append(o);
  }
  monitorFps.value=String(c.fps);usable=true;
  monitorFpsStatus.textContent=save?'適用・保存済み':'設定値を読み込みました';
 }catch(e){
  monitorFpsStatus.textContent=(save?'保存失敗: ':'読み込み失敗: ')+e.message;
  if(!save)usable=false;
 }finally{
  monitorFpsBusy=false;monitorFps.disabled=!usable;monitorFpsSave.disabled=!usable;
 }
}
monitorFpsSave.addEventListener('click',()=>monitorFpsRequest(true));
const monitorQuality=document.getElementById('monitorQuality');
const monitorCodecSave=document.getElementById('monitorCodecSave');
const monitorCodecStatus=document.getElementById('monitorCodecStatus');
let monitorCodecBusy=false,monitorCodecReady=false;
function monitorCodecControls(){
 monitorQuality.disabled=monitorCodecSave.disabled=monitorCodecBusy||!monitorCodecReady;
}
async function monitorCodecRequest(save){
 if(monitorCodecBusy)return;
 const quality=Number(monitorQuality.value);
 if(save&&(!Number.isInteger(quality)||quality<1||quality>100)){
  monitorCodecStatus.textContent='JPEG品質は1～100の整数です';return;
 }
 monitorCodecBusy=true;monitorCodecControls();
 try{
  const res=await fetch('/api/stage1/perception',save?{
   method:'POST',headers:{'Content-Type':'application/json'},
   body:JSON.stringify({quality})
  }:{cache:'no-store'});
  if(!res.ok)throw Error('HTTP '+res.status);
  const c=await res.json();
  if(c.codec!=='mjpeg'||!Number.isInteger(c.quality)||c.quality<1||c.quality>100)
   throw Error('invalid codec settings');
  monitorQuality.value=String(c.quality);monitorCodecReady=true;
  monitorCodecStatus.textContent=save?'適用・保存済み':'設定値を読み込みました';
 }catch(e){
  monitorCodecStatus.textContent=(save?'保存失敗: ':'読み込み失敗: ')+e.message;
  if(!save)monitorCodecReady=false;
 }finally{monitorCodecBusy=false;monitorCodecControls();}
}
monitorCodecSave.addEventListener('click',()=>monitorCodecRequest(true));
const dt=document.getElementById('detectionTest'),dtStatus=document.getElementById('dtStatus');
const dtStart=document.getElementById('dtStart'),dtStop=document.getElementById('dtStop');
const dtApply=document.getElementById('dtApply'),dtStatsReset=document.getElementById('dtStatsReset');
const dtChecks=['dtBody','dtFace','dtGaze'].map(id=>document.getElementById(id));
const dtSpecs=[
 ['body_threshold','身体・検知閾値',35,1,100,'%','低くすると遠距離や部分的な身体を拾いやすくなりますが、誤検知も増えます。'],
 ['body_follow','身体・追従採用閾値',50,1,100,'%','検知した身体を首の追従対象として採用する最低信頼度。高いほど採用条件が厳しくなります。'],
 ['face_threshold','顔・検知閾値',55,1,100,'%','低いほど横顔や暗い顔を拾いやすくなりますが、誤検知も増えます。'],
 ['face_follow','顔・追従採用閾値',55,1,100,'%','検知した顔を追従対象として採用する最低信頼度。高いほど採用条件が厳しくなります。'],
 ['nms','顔・NMS閾値',40,1,100,'%','同じ顔の重複枠を抑制する基準。低いほど重複を強く抑えます。'],
 ['min_face','目線・最小顔サイズ',48,16,120,'px','目線判定に必要な顔枠の短辺。小さい値は遠距離でも判定しますが精度が落ちる場合があります。'],
 ['contact','目線・一致角度',22,1,60,'°','視線の正面からの角度がこの値以下なら一致。大きいほど一致と判定しやすくなります。'],
 ['away','目線・離脱角度',28,1,90,'°','視線の正面からの角度がこの値以上なら離脱。大きいほど離脱条件が厳しくなります。一致角度より大きくします。']
];
const dtInputs={};
let dtHydrated=false,dtEdited=false;
const dtSaveNormal=document.getElementById('dtSaveNormal'),dtLoadNormal=document.getElementById('dtLoadNormal'),dtSaveStatus=document.getElementById('dtSaveStatus');
function dtMarkEdited(){dtEdited=true;dtSaveStatus.textContent='入力値変更・未保存';}
dtChecks.forEach(c=>c.addEventListener('change',dtMarkEdited));
for(const [key,name,def,min,max,unit,desc] of dtSpecs){
 const row=document.createElement('div');row.className='dt-field';
 const label=document.createElement('label');label.textContent=name+'（'+unit+'）';
 const field=document.createElement('input');field.type='number';field.min=min;field.max=max;field.step=1;field.value=def;dtInputs[key]=field;field.addEventListener('input',dtMarkEdited);
 field.id='dtInput_'+key;label.htmlFor=field.id;row.append(label,field);
 const reset=document.createElement('button');reset.type='button';reset.textContent='初期値';reset.onclick=()=>{field.value=def;dtMarkEdited();};row.append(reset);
 const info=document.createElement('small');info.className='dt-info';info.title=desc;info.textContent='初期 '+def+unit+' / 範囲 '+min+'〜'+max+unit;label.title=desc;row.append(info);
 const current=document.createElement('small');current.className='dt-current';current.id='dtCurrent_'+key;info.append('　',current);
 document.getElementById('dtFields').append(row);
}
document.getElementById('dtReset').onclick=()=>{for(const [key,,def] of dtSpecs)dtInputs[key].value=def;dtChecks.forEach(c=>c.checked=true);dtMarkEdited();};
const dtClient=(Math.floor(Math.random()*2147483646)+1);
let dtSelected=false,dtTimer=null,dtBusy=false,dtOwned=false,dtState=0,dtAvailable=false,dtApplied=null;
let dtPending=null,dtKnown=false,dtOwner=0,dtLeaving=false;
const dtActions=[];
function dtFill(config,mask){
 for(const [key] of dtSpecs)dtInputs[key].value=config[key];
 if(mask)dtChecks.forEach((c,i)=>c.checked=Boolean(config.mask&(1<<i)));
}
function dtQueue(action,values){
 if(dtActions.length>=8){dtSaveStatus.textContent='設定要求が混雑しています。再度操作してください';return;}
 dtActions.push({action,values});dtSaveStatus.textContent='設定要求を受付';dtWakePoll();
}
function dtReservationStatus(){
 if(!dtPending)return;
 dtStatus.textContent=dtPending.action==='start'?'開始予約中：AI待機・操作可能になると自動開始します':'停止予約中：処理可能になり次第停止します';
}
function dtValues(normal=false){
 const mask=normal?7:dtChecks.reduce((n,c,i)=>n|(c.checked?1<<i:0),0);
 if(!mask)throw Error('検知対象を1つ以上選択してください');
 const values={mask};
 for(const [key,,def,min,max] of dtSpecs){
  const n=Number(dtInputs[key].value);
  if(!dtInputs[key].value||!Number.isInteger(n)||n<min||n>max)throw Error(key+'：範囲外です');
  values[key]=n;
 }
 if(values.contact>=values.away)throw Error('離脱角度は一致角度より大きくしてください');
 return values;
}
function dtControls(){
 dtStart.disabled=false;
 dtStop.disabled=false;
 const permitted=dtHydrated&&dtKnown&&(dtState===0||(dtOwned&&dtState===2));
 dtApply.disabled=!permitted;
 dtSaveNormal.disabled=!permitted;
 dtLoadNormal.disabled=false;
 dtStatsReset.disabled=!(dtKnown&&dtOwned&&dtState===2);
}
function dtRender(d){
 dtKnown=true;dtOwner=d.owner;dtState=d.state;dtAvailable=Boolean(d.available);dtOwned=d.owner===dtClient&&dtState!==0;
 dtApplied=d.config;
 if(!dtHydrated){
  if(!dtEdited)dtFill(d.config,true);
  dtHydrated=true;
 }
 if(dtPending?.action==='start'&&!dtPending.values){
  try{dtPending.values=dtValues();}catch(e){dtPending=null;dtSaveStatus.textContent=e.message;}
 }
 const labels=['停止中','起動要求中','検知テスト中','停止処理中'];
 dtStatus.textContent=labels[dtState]||'不明';
 if(dtState===0)dtStatus.textContent+=dtAvailable?'：開始できます':'：AIが待機状態になるまでお待ちください';
 else if(!dtOwned)dtStatus.textContent+='（別の画面で操作中）';
 else if(dtState===2)dtStatus.textContent+='：'+['身体','顔','目線'].filter((_,i)=>d.config.mask&(1<<i)).join('・');
 for(const [key,,,,,unit] of dtSpecs)document.getElementById('dtCurrent_'+key).textContent='適用中：'+(dtState===2?d.config[key]+unit:'—');
 dtReservationStatus();
 dtControls();
}
async function dtRequest(action,values){
 if(dtBusy)return false;
 dtBusy=true;dtControls();
 const controller=new AbortController(),timeout=setTimeout(()=>controller.abort(),3500);
 try{
  const body=action?JSON.stringify({action,client:dtClient,...values}):null;
  const res=await fetch('/api/stage1/perception/test',body?{method:'POST',headers:{'Content-Type':'application/json'},body,signal:controller.signal}:{cache:'no-store',signal:controller.signal});
  if(!res.ok){
   if(res.status===409)dtOwned=false;
   throw Error('HTTP '+res.status);
  }
  const d=await res.json();
  if(action==='load_normal'||action==='save_normal'){
   if(typeof d.device!=='string'||!d.vision||dtSpecs.some(([key,,def,min,max])=>!Number.isInteger(d.vision[key])||d.vision[key]<min||d.vision[key]>max))throw Error('invalid normal settings');
   if(action==='load_normal'){dtFill(d.vision,false);dtEdited=true;}
   dtSaveStatus.textContent=(action==='save_normal'?'この端末の通常設定を保存済み':'この端末の通常設定を読み込みました')+'（'+d.device+'）';
   return true;
  }
  if(!Number.isInteger(d.state)||!d.config)throw Error('invalid test status');
  dtRender(d);
  if(action==='apply')dtSaveStatus.textContent='テスト設定を本体に保存済み';
  if(action==='start')dtSaveStatus.textContent='テスト設定を本体に保存済み';
  return true;
 }catch(e){
  if(action==='load_normal'||action==='save_normal'||action==='apply')dtSaveStatus.textContent='設定要求失敗・未確認：'+e.message+'（通常設定は読み込みで確認できます）';
  else dtStatus.textContent='検知テスト要求失敗・未確認：'+e.message;
  dtAvailable=false;dtKnown=false;return false;
 }
 finally{
  clearTimeout(timeout);dtBusy=false;dtControls();
  if(dtLeaving){
   if(dtOwned||action==='start')dtSendStopBeacon();
   dtLeaving=false;
  }
 }
}
function dtSendStopBeacon(){
 const body=new Blob([JSON.stringify({action:'stop',client:dtClient})],{type:'application/json'});
 navigator.sendBeacon('/api/stage1/perception/test',body);
}
async function dtPoll(){
 clearTimeout(dtTimer);
 if(!dtSelected||document.hidden)return;
 if(dtBusy){dtWakePoll();return;}
 const pending=dtPending;
 if(pending&&dtKnown){
  if(pending.action==='start'&&dtOwned&&dtState===2){
   dtPending=null;
  }else if(pending.action==='stop'&&(dtState===0||(!dtOwned&&dtOwner!==dtClient))){
   dtPending=null;
  }else if((pending.action==='start'&&dtState===0&&dtAvailable)||(pending.action==='stop'&&dtOwned&&dtState!==3)){
   const ok=await dtRequest(pending.action,pending.values);
   if(ok&&dtPending===pending&&((pending.action==='start'&&dtOwned&&dtState===2)||(pending.action==='stop'&&dtState===0)))dtPending=null;
  }
 }
 if(dtSelected&&!document.hidden&&!dtBusy&&dtActions.length){
  const next=dtActions[0];
  const normalRead=next.action==='load_normal';
  if(normalRead||(dtKnown&&(dtState===0||(dtOwned&&dtState===2)))){
   dtActions.shift();
   await dtRequest(next.action,next.values);
  }else if(dtKnown&&dtState===2&&!dtOwned){
   dtActions.shift();dtSaveStatus.textContent='別の画面がテストを操作中です';
  }
 }
 if(dtSelected&&!document.hidden&&!dtBusy)await dtRequest(dtOwned?'heartbeat':null);
 dtReservationStatus();
 if(dtSelected&&!document.hidden)dtTimer=setTimeout(dtPoll,1000);
}
function dtWakePoll(){
 clearTimeout(dtTimer);
 if(dtSelected&&!document.hidden)dtTimer=setTimeout(function retry(){
  if(!dtSelected||document.hidden)return;
  if(dtBusy){dtTimer=setTimeout(retry,100);return;}
  dtPoll();
 },0);
}
function dtLeave(){
 clearTimeout(dtTimer);dtPending=null;dtActions.length=0;dtKnown=false;
 if(dtBusy)dtLeaving=true;
 if(dtOwned||dtBusy)dtSendStopBeacon();
}
dtStart.onclick=()=>{try{dtPending={action:'start',values:dtHydrated||dtEdited?dtValues():null};dtReservationStatus();dtWakePoll();}catch(e){dtStatus.textContent=e.message;}};
dtStop.onclick=()=>{dtPending={action:'stop'};dtReservationStatus();dtWakePoll();};
dtApply.onclick=()=>{try{
 const values=dtValues();
 if(dtPending?.action==='start')dtPending.values=values;
 dtQueue('apply',values);
}catch(e){dtSaveStatus.textContent=e.message;}};
dtStatsReset.onclick=()=>{if(dtApplied)dtQueue('apply',dtApplied);};
dtSaveNormal.onclick=()=>{try{dtQueue('save_normal',dtValues(true));}catch(e){dtSaveStatus.textContent=e.message;}};
dtLoadNormal.onclick=()=>dtQueue('load_normal');
document.addEventListener('visibilitychange',()=>{if(document.hidden)dtLeave();else if(dtSelected)dtPoll();});
window.addEventListener('pagehide',dtLeave);
function showSettingsPage(){
 const hash=location.hash.slice(1),requested=pageAliases[hash]||hash;
 const selected=pageLinks.find(a=>a.dataset.page===requested)||pageLinks[0];
 const key=selected.dataset.page;
 const group=selected.closest("details");if(group)group.open=true;
 pages.forEach(p=>{p.hidden=p.dataset.settingsPage!==key;});
 pageLinks.forEach(a=>{if(a===selected)a.setAttribute('aria-current','page');else a.removeAttribute('aria-current');});
 const monitorSelected=key==='face-monitor';
 if(dtSelected&&!monitorSelected)dtLeave();
 dtSelected=monitorSelected;
 if(dtSelected&&!document.hidden)dtPoll();
 pageTitle.textContent=selected.textContent;
 pageTitle.hidden=monitorSelected;
 if(monitorSelected){
  if(!faceMonitorFrame.firstElementChild){
   const frame=document.createElement('iframe');
   frame.title=selected.textContent;
   frame.src='/face-monitor';
   faceMonitorFrame.append(frame);
   monitorFpsRequest(false);
   monitorCodecRequest(false);
  }
 }else{
  faceMonitorFrame.replaceChildren();
 }
 if(key==='voice'||key==='spontaneous'){
  const save=pages.find(p=>p.dataset.settingsPage===key).querySelector('.voice-save');
  save.append(document.getElementById('voiceStatus'));
 }
 document.getElementById('setupSharedStatus').hidden=!['conversation','wakeword','audio-output','wifi','device','deviceInfo'].includes(key);
 window.scrollTo(0,0);
}
window.addEventListener('hashchange',showSettingsPage);
showSettingsPage();
const form=document.getElementById('settings'),status=document.getElementById('status');
const f=form.elements;
const time=n=>String(Math.floor(n/60)).padStart(2,'0')+':'+String(n%60).padStart(2,'0');
const minute=t=>{const [h,m]=t.split(':').map(Number);return h*60+m;};
async function load(){
 try {
  const res=await fetch('/api/stage1',{cache:'no-store'});
  if(!res.ok)throw Error('HTTP '+res.status);
  const c=await res.json();
  f.wake.value=time(c.wake_minute);f.sleep.value=time(c.sleep_minute);
  f.theatre.checked=c.theatre;f.naps.checked=c.naps;f.chance.value=c.nap_chance;
  f.theatreMin.value=c.theatre_min_seconds;f.theatreMax.value=c.theatre_max_seconds;
  f.napIdleMin.value=c.nap_idle_min_minutes;f.napIdleMax.value=c.nap_idle_max_minutes;
  f.napSleepMin.value=c.nap_sleep_min_minutes;f.napSleepMax.value=c.nap_sleep_max_minutes;
  status.textContent='読み込み完了';
 }catch(e){status.textContent='読み込み失敗: '+e.message;}
}
form.addEventListener('submit',async e=>{
 e.preventDefault();
 if(!form.reportValidity())return;
 if(f.wake.value===f.sleep.value){status.textContent='起床・就寝時刻は異なる値にしてください';return;}
 for(const [lo,hi] of [['theatreMin','theatreMax'],['napIdleMin','napIdleMax'],['napSleepMin','napSleepMax']]){
  if(Number(f[lo].value)>Number(f[hi].value)){
   status.textContent='最短時間は最長時間以下にしてください';return;
  }
 }
 const data={wake_minute:minute(f.wake.value),sleep_minute:minute(f.sleep.value),
 theatre:f.theatre.checked,naps:f.naps.checked,nap_chance:Number(f.chance.value),
 theatre_min_seconds:Number(f.theatreMin.value),theatre_max_seconds:Number(f.theatreMax.value),
 nap_idle_min_minutes:Number(f.napIdleMin.value),nap_idle_max_minutes:Number(f.napIdleMax.value),
 nap_sleep_min_minutes:Number(f.napSleepMin.value),nap_sleep_max_minutes:Number(f.napSleepMax.value)};
 status.textContent='保存中…';
 try{
  const res=await fetch('/api/stage1',{method:'POST',
   headers:{'Content-Type':'application/json'},body:JSON.stringify(data)});
  if(!res.ok)throw Error('HTTP '+res.status+': '+await res.text());
  status.textContent='保存しました。設定は反映済みです。';
 }catch(e){status.textContent='保存失敗: '+e.message;}
});
document.getElementById('servoActions').addEventListener('click',async e=>{
 const button=e.target.closest('button[data-action]');
 if(!button)return;
 const status=document.getElementById('actionStatus');
 button.disabled=true;status.textContent='要求中…';
 try{
  const res=await fetch('/api/stage1/action',{method:'POST',
   headers:{'Content-Type':'application/json'},
   body:JSON.stringify({action:button.dataset.action})});
  if(!res.ok)throw Error(res.status===409?'動作中または利用できません':'HTTP '+res.status);
  status.textContent='動作要求を受け付けました。';
 }catch(e){status.textContent='失敗: '+e.message;}
 finally{button.disabled=false;}
});
const rgbActions=document.getElementById('rgbActions'),rgbStatus=document.getElementById('rgbStatus');
rgbActions.addEventListener('click',async e=>{
 const button=e.target.closest('button[data-rgb]');
 if(!button||button.disabled)return;
 const buttons=rgbActions.querySelectorAll('button');
 buttons.forEach(b=>b.disabled=true);
 rgbStatus.textContent='要求中…';
 try{
  const res=await fetch('/api/stage1/action',{method:'POST',
   headers:{'Content-Type':'application/json'},
   body:JSON.stringify({action:'rgb:'+button.dataset.rgb})});
  if(!res.ok)throw Error(res.status===409?'会話・発話・演出中、または利用できません':'HTTP '+res.status);
  rgbStatus.textContent=button.textContent+'：LED動作要求を受け付けました。';
 }catch(e){rgbStatus.textContent='失敗: '+e.message;}
 finally{buttons.forEach(b=>b.disabled=false);}
});
const voiceForm=document.getElementById('voiceSettings'),v=voiceForm.elements;
 const voiceStatus=document.getElementById('voiceStatus'),voiceFields=['morning','bedtime','touch','wake_word','wake_reply','timer','snore','sleep_talk_prompt','snore_min','snore_max','talk_min','talk_max','monologue_enabled','monologue_prompt','monologue_min','monologue_max','mouth_percent','conversation_remark_percent'];
const wakeReplyStatus=document.getElementById('wakeReplyStatus');
const wakeReplyLabels={disabled:'返事なし',waiting:'音源作成待ち（開始要求受付済み）',
 waiting_power:'音源作成待ち（低電力保護中）',waiting_startup:'音源作成待ち（起動処理中）',
 waiting_network:'音源作成待ち（ネットワーク・通信準備）',waiting_conversation:'音源作成待ち（会話・発話の終了待ち）',
 waiting_mode:'音源作成待ち（現在の動作状態）',waiting_error:'音源作成待ち（前回の通信エラー）',
 waiting_audio:'音源作成待ち（音声再生の終了待ち）',waiting_transport:'音源作成待ち（通信接続の終了待ち）',
 waiting_storage:'音源作成待ち（SD処理の終了待ち）',preparing:'音源作成・準備中…',
 ready:'音源準備完了（再生可能）',failed:'音源作成失敗（再保存してください）',canceled:'音源作成中断（再保存してください）'};
let wakeReplyPoll=0;
function showWakeReplyStatus(state){
 const revision=++wakeReplyPoll;
 wakeReplyStatus.textContent=wakeReplyLabels[state]||'音源状態不明';
 if(state!=='preparing'&&!(typeof state==='string'&&state.startsWith('waiting')))return;
 const poll=async()=>{
  if(revision!==wakeReplyPoll)return;
  if(document.hidden){setTimeout(poll,2000);return;}
  try{
   const r=await fetch('/api/stage1/voice?wake_reply_status=1',{cache:'no-store'});
   if(!r.ok)throw Error('HTTP '+r.status);
   const data=await r.json();
   if(revision===wakeReplyPoll)showWakeReplyStatus(data.wake_reply_status);
  }catch(e){
   if(revision!==wakeReplyPoll)return;
   wakeReplyStatus.textContent='音源状態の取得失敗（再確認中）';
   setTimeout(poll,2000);
  }
 };
 setTimeout(poll,1000);
}
async function loadVoice(){
 try{
  const r=await fetch('/api/stage1/voice',{cache:'no-store'});
  if(!r.ok)throw Error('HTTP '+r.status);
   const data=await r.json();for(const field of voiceFields){
    if(field==='monologue_enabled')v[field].checked=!!data[field];else v[field].value=data[field]??'';
   }
  document.getElementById('mouthValue').textContent=v.mouth_percent.value+'%';
  voiceStatus.textContent='読み込み完了';
  showWakeReplyStatus(data.wake_reply_status);
 }catch(e){voiceStatus.textContent='読み込み失敗: '+e.message;}
}
// Commit on completed slider changes, not on every input tick.
const mouthOutput=document.getElementById('mouthValue'),mouthStatus=document.getElementById('mouthStatus');
let mouthPending=null,mouthSaving=false;
v.mouth_percent.addEventListener('input',()=>{mouthOutput.textContent=v.mouth_percent.value+'%';});
v.mouth_percent.addEventListener('change',async()=>{
 mouthPending=Number(v.mouth_percent.value);
 if(mouthSaving)return;
 mouthSaving=true;
 while(mouthPending!==null){
  const value=mouthPending;mouthPending=null;mouthStatus.textContent='NVSへ保存中…';
  try{
   const r=await fetch('/api/stage1/voice',{method:'POST',headers:{'Content-Type':'application/json'},
    body:JSON.stringify({mouth_percent:value})});
   if(!r.ok)throw Error('HTTP '+r.status+': '+await r.text());
   mouthStatus.textContent=value+'%で保存しました（SD同期は非同期）';
  }catch(e){mouthStatus.textContent='保存失敗: '+e.message;}
 }
 mouthSaving=false;
});
voiceForm.addEventListener('submit',async e=>{
 e.preventDefault();
 for(const field of voiceFields){
  const el=v[field];if(el.checkValidity())continue;
  voiceStatus.textContent='入力値が不正です: '+field;
  const page=el.closest('[data-settings-page]');
  if(page&&page.hidden)location.hash=page.dataset.settingsPage;
  setTimeout(()=>el.reportValidity(),0);return;
 }
  for(const [low,high] of [['snore_min','snore_max'],['talk_min','talk_max'],['monologue_min','monologue_max']]){
  if(Number(v[low].value)>Number(v[high].value)){voiceStatus.textContent='最短間隔は最長以下にしてください';return;}
 }
 const enc=new TextEncoder();
  for(const field of ['morning','bedtime','touch','wake_word','wake_reply','timer','snore','sleep_talk_prompt','monologue_prompt']){
   const max=field==='wake_reply'?128:(field==='snore'||field==='sleep_talk_prompt')?256:512;
  if(enc.encode(v[field].value).length>max){voiceStatus.textContent=field+'は'+max+'バイト以内にしてください';return;}
 }
  const data={};for(const field of voiceFields)data[field]=field==='monologue_enabled'?v[field].checked:
   ['snore_min','snore_max','talk_min','talk_max','monologue_min','monologue_max','mouth_percent','conversation_remark_percent'].includes(field)?Number(v[field].value):v[field].value;
 const submits=[...voiceForm.querySelectorAll('button[type="submit"]')];
 submits.forEach(b=>b.disabled=true);
 ++wakeReplyPoll;
 voiceStatus.textContent='保存中…';
 wakeReplyStatus.textContent='設定保存中…';
 try{
  const r=await fetch('/api/stage1/voice',{method:'POST',
   headers:{'Content-Type':'application/json'},body:JSON.stringify(data)});
  if(!r.ok)throw Error('HTTP '+r.status+': '+await r.text());
  const result=await r.json();
  voiceStatus.textContent='設定を保存しました';
  showWakeReplyStatus(result.wake_reply_status);
 }catch(error){
  voiceStatus.textContent='保存失敗: '+error.message;
  wakeReplyStatus.textContent='音源状態未確認（設定を再保存してください）';
 }finally{submits.forEach(b=>b.disabled=false);}
});
const testSpeech=document.getElementById('testSpeech');
testSpeech.addEventListener('click',async()=>{
 const message=document.getElementById('testSpeechStatus');
 const value=document.getElementById('testSpeechText').value;
 const size=new TextEncoder().encode(value).length;
 if(!size||size>512){message.textContent='文章はUTF-8で1～512バイトにしてください';return;}
 testSpeech.disabled=true;message.textContent='発話を要求中…';
 try{
  const res=await fetch('/api/stage1/voice/test',{method:'POST',
   headers:{'Content-Type':'application/json'},body:JSON.stringify({text:value})});
  if(!res.ok)throw Error('HTTP '+res.status+': '+await res.text());
  message.textContent='音声要求を受け付けました。再生結果は本体ログで確認してください。';
 }catch(e){message.textContent='発話できません: '+e.message;}
 finally{testSpeech.disabled=false;}
});
const testMonologue=document.getElementById('testMonologue');
testMonologue.addEventListener('click',async()=>{
 const message=document.getElementById('testMonologueStatus'),value=v.monologue_prompt.value;
 const size=new TextEncoder().encode(value).length;
 if(!size||size>512){message.textContent='独り言への指示はUTF-8で1～512バイトにしてください';return;}
 testMonologue.disabled=true;message.textContent='要求中…';
 try{
  const res=await fetch('/api/stage1/voice/test',{method:'POST',headers:{'Content-Type':'application/json'},
   body:JSON.stringify({kind:'monologue',text:value})});
  if(!res.ok)throw Error(res.status===409?'会話中または発話中です':'HTTP '+res.status);
  message.textContent='独り言を受け付けました';
 }catch(e){message.textContent='失敗: '+e.message;}
 finally{testMonologue.disabled=false;}
});
const quietStatus=document.getElementById('quietStatus'), q=id=>document.getElementById(id);
let quietLoaded=false,quietPending=false,quietData=null;
function quietButtons(){
 for(const id of ['quietApply','quietApplyUntil','quietSave','quietCancel'])
  q(id).disabled=!quietLoaded||quietPending||(id==='quietCancel'&&!quietData.active);
}
function renderQuiet(data,fill){
 quietData=data;quietLoaded=true;
 if(fill){q('quietEnabled').checked=data.settings.enabled;q('quietDaily').checked=data.settings.daily;q('quietStart').value=data.settings.start_time;q('quietEnd').value=data.settings.end_time;}
 quietStatus.textContent=!data.clock_ready?'本体の時刻同期を待っています。':data.active?'お黙りモード中 ／ '+new Date(data.until*1000).toLocaleString('ja-JP')+' まで（残り約'+Math.max(1,Math.ceil(data.remaining_seconds/60))+'分）':'通常動作中'+(data.settings.enabled?' ／ '+(data.settings.daily?'毎日予約あり':data.settings.once_end>data.now?'一回予約あり':'一回予約終了'):'');
 quietButtons();
}
async function loadQuiet(){
 if(quietPending)return;
 try{const res=await fetch('/api/stage1/quiet',{cache:'no-store'});if(!res.ok)throw Error('HTTP '+res.status);const data=await res.json();if(!quietPending)renderQuiet(data,!quietLoaded);}
 catch(e){quietStatus.textContent='状態を取得できません: '+e.message;}
}
async function setQuiet(body){
 if(!quietLoaded||quietPending)return;
 quietPending=true;quietButtons();q('quietActionStatus').textContent='保存して反映中…';
 try{
  const res=await fetch('/api/stage1/quiet',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(body)});
  if(!res.ok)throw Error(await res.text());
  renderQuiet(await res.json(),body.action==='schedule');
  q('quietActionStatus').textContent=body.action==='cancel'?'今回のお黙りモードを解除しました。':'保存して反映しました。';
 }catch(e){q('quietActionStatus').textContent='保存失敗: '+e.message;}
 finally{quietPending=false;quietButtons();}
}
q('quietCancel').addEventListener('click',()=>setQuiet({action:'cancel'}));
q('quietApply').addEventListener('click',()=>{const n=Number(q('quietMinutes').value);if(!Number.isInteger(n)||n<1||n>1440){q('quietActionStatus').textContent='時間は1～1440分で指定してください。';return;}setQuiet({action:'minutes',minutes:n});});
q('quietApplyUntil').addEventListener('click',()=>{if(q('quietUntil').value)setQuiet({action:'until',end_time:q('quietUntil').value});});
q('quietSave').addEventListener('click',()=>{const start=q('quietStart').value,end=q('quietEnd').value;if(!start||!end||start===end){q('quietActionStatus').textContent='開始と終了は異なる時刻を指定してください。';return;}setQuiet({action:'schedule',enabled:q('quietEnabled').checked,daily:q('quietDaily').checked,start_time:start,end_time:end});});
setInterval(loadQuiet,10000);
const environmentInfo=document.getElementById('environmentInfo');
const environmentStatus=document.getElementById('environmentStatus');
const environmentRegion=document.getElementById('environmentRegion');
const environmentKey=document.getElementById('environmentKey');
const environmentClearKey=document.getElementById('environmentClearKey');
const environmentSave=document.getElementById('environmentSave');
let environmentLoaded=false,environmentPending=false;
async function loadEnvironment(){
 try{
  const response=await fetch('/api/stage1/environment',{cache:'no-store'});
  if(!response.ok)throw Error('HTTP '+response.status+': '+await response.text());
  const d=await response.json();
  if(!environmentLoaded){environmentRegion.value=d.region_override||'';environmentLoaded=true;environmentSave.disabled=false;}
  const place=d.location_valid?(d.region_name||d.city||'取得済み')+' ('+d.latitude.toFixed(4)+', '+d.longitude.toFixed(4)+')':'位置情報は未取得です';
  const weather=d.weather_valid?(d.weather_stale?'前回の天気: ':'現在の天気: ')+d.description+' / '+d.temperature_c.toFixed(1)+'℃ / 湿度'+d.humidity_percent+'% / '+d.weather_age_minutes+'分前':'天気は未取得です';
  environmentInfo.textContent=place+'\n'+weather;
  environmentStatus.textContent=(d.weather_key_set?'APIキー登録済み':'APIキー未登録')+' / 地域HTTP '+d.location_http+' / 天気HTTP '+d.weather_http+(d.fetching?' / 取得中':'')+(d.sd_pending?' / SD同期待ち':'');
 }catch(e){environmentStatus.textContent='読込失敗: '+e.message;}
}
environmentSave.addEventListener('click',async()=>{
 if(!environmentLoaded||environmentPending)return;
 const encoder=new TextEncoder();
 if(encoder.encode(environmentRegion.value.trim()).length>127||encoder.encode(environmentKey.value.trim()).length>128){environmentStatus.textContent='地域名は127バイト、APIキーは128バイト以内です';return;}
 environmentPending=true;environmentSave.disabled=true;environmentStatus.textContent='NVSへ保存中…';
 try{
  const response=await fetch('/api/stage1/environment',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({region_name:environmentRegion.value.trim(),weather_api_key:environmentKey.value.trim(),clear_key:environmentClearKey.checked})});
  if(!response.ok)throw Error('HTTP '+response.status+': '+await response.text());
  environmentKey.value='';environmentClearKey.checked=false;await loadEnvironment();
  environmentStatus.textContent='NVSへ保存しました。位置・天気は待機中に取得します。SDバックアップは非同期です。';
 }catch(e){environmentStatus.textContent='保存失敗: '+e.message;}
 finally{environmentPending=false;environmentSave.disabled=false;}
});
document.getElementById('environmentReload').addEventListener('click',loadEnvironment);
const wifiList=document.getElementById('wifiNetworks'),wifiStatus=document.getElementById('wifiStatus');
let wifiSaved=[],wifiActive='';
const ipFields=[['ip','IPアドレス'],['subnet','サブネットマスク'],['gw','ゲートウェイ'],['dns1','DNS1'],['dns2','DNS2（任意）']];
function wifiRow(data={}){
 const row=document.createElement('div');row.className='wifi-network';
 row.dataset.originalSsid=data.ssid||'';
 row.innerHTML='<div class="fields"><label>SSID<input class="wifi-ssid" type="text" maxlength="32" required></label>'+
 '<label>パスワード<input class="wifi-pass" type="password" maxlength="63" autocomplete="new-password" placeholder="変更する場合のみ入力"></label></div>'+
 '<label class="check"><input class="wifi-clear" type="checkbox">パスワードを空にする（オープンWi-Fi）</label>'+
 '<label>IPアドレスの取得方法<select class="wifi-mode"><option value="dhcp">DHCP（自動取得）</option><option value="static">Static（固定IP）</option></select></label>'+
 '<div class="wifi-static fields" hidden></div>'+
 '<label class="check"><input class="wifi-reconnect" type="checkbox">保存後、Wi-Fiへ再接続</label>'+
 '<div class="wifi-action"><button class="wifi-save" type="button">このSSIDを保存</button><button class="wifi-delete" type="button">削除</button></div>';
 row.querySelector('.wifi-ssid').value=data.ssid||'';
 row.querySelector('.wifi-mode').value=data.mode==='static'?'static':'dhcp';
 row.querySelector('.wifi-reconnect').checked=!data.ssid||data.ssid===wifiActive;
 row.querySelector('.wifi-delete').disabled=!data.ssid||data.ssid===wifiActive||wifiSaved.length<=1;
 const region=row.querySelector('.wifi-static');
 for(const [key,label] of ipFields){
   const wrapper=document.createElement('label'),field=document.createElement('input');
   wrapper.textContent=label;field.type='text';field.className='wifi-'+key;field.maxLength=15;
   field.placeholder=key==='subnet'?'255.255.255.0':(key==='dns2'?'省略可':'192.168.1.1');
   field.value=data[key]||'';wrapper.append(field);region.append(wrapper);
 }
 const toggle=()=>{
   const fixed=row.querySelector('.wifi-mode').value==='static';
   region.hidden=!fixed;
   for(const [key] of ipFields){
     const field=row.querySelector('.wifi-'+key);
     field.required=fixed&&key!=='dns2';field.disabled=!fixed;
   }
 };
 row.querySelector('.wifi-mode').addEventListener('change',toggle);toggle();
 row.querySelector('.wifi-clear').addEventListener('change',()=>{
   row.querySelector('.wifi-pass').disabled=row.querySelector('.wifi-clear').checked;
 });
 row.querySelector('.wifi-save').addEventListener('click',async()=>{
   const ssid=row.querySelector('.wifi-ssid').value.trim();
   if(!ssid){wifiStatus.textContent='SSIDを入力してください';return;}
   const encoder=new TextEncoder();
   if(encoder.encode(ssid).length>32||encoder.encode(row.querySelector('.wifi-pass').value).length>63){
     wifiStatus.textContent='SSIDは32バイト、パスワードは63バイト以内です';return;
   }
   if(!row.querySelector('.wifi-ssid').reportValidity())return;
   const payload={action:'save',ssid:ssid,password:row.querySelector('.wifi-pass').value,
    clear_password:row.querySelector('.wifi-clear').checked,
    mode:row.querySelector('.wifi-mode').value,
    reconnect:row.querySelector('.wifi-reconnect').checked};
   if(payload.mode==='static'){
     for(const [key] of ipFields){
       const field=row.querySelector('.wifi-'+key);
       if(!field.reportValidity())return;
       const value=field.value.trim();
       if(key==='dns2'&&!value)continue;
       if(!/^([0-9]{1,3}\.){3}[0-9]{1,3}$/.test(value)||
         value.split('.').some(part=>Number(part)>255)){
         wifiStatus.textContent=key+'には正しいIPv4アドレスを指定してください';return;
       }
       payload[key]=value;
     }
   }
   const renamed=!!row.dataset.originalSsid&&row.dataset.originalSsid!==ssid;
   await wifiRequest(payload);
   if(renamed)wifiStatus.textContent+=' 旧SSIDは復旧用に残しました。';
 });
 row.querySelector('.wifi-delete').addEventListener('click',async()=>{
   if(!row.dataset.originalSsid||row.dataset.originalSsid===wifiActive)return;
   if(!confirm('SSID「'+row.dataset.originalSsid+'」を削除しますか？'))return;
   await wifiRequest({action:'delete',ssid:row.dataset.originalSsid});
 });
 wifiList.append(row);
}
async function wifiLoad(){
 wifiStatus.textContent='Wi-Fi設定を読み込み中…';
 try{
   const response=await fetch('/api/stage1/wifi',{cache:'no-store'});
   if(!response.ok)throw Error('HTTP '+response.status+': '+await response.text());
   const data=await response.json();
   wifiActive=data.connected?data.connected_ssid:'';
   wifiSaved=data.networks||[];
   document.getElementById('wifiCurrent').textContent=data.connected?
    '現在の接続: '+data.connected_ssid+' / IP: '+data.connected_ip:'Wi-Fiは未接続です';
   wifiList.replaceChildren();wifiSaved.forEach(wifiRow);
   wifiStatus.textContent=data.sd_pending?'読み込み完了 / SD同期待ち':'読み込み完了';
 }catch(err){wifiStatus.textContent='読み込み失敗: '+err.message;}
}
async function wifiRequest(payload){
 wifiStatus.textContent='NVSへ保存中…';
 try{
   const response=await fetch('/api/stage1/wifi',{method:'POST',
     headers:{'Content-Type':'application/json'},body:JSON.stringify(payload)});
   if(!response.ok)throw Error('HTTP '+response.status+': '+await response.text());
   const result=await response.json();
   await wifiLoad();
   wifiStatus.textContent=result.saved_nvs?
     'NVSへ保存済み。SDバックアップは同期待ち'+
      (result.reconnect?'。Wi-Fiを再接続します。':'。'):'保存結果を確認してください';
 }catch(err){wifiStatus.textContent='保存失敗: '+err.message;}
}
document.getElementById('wifiAdd').addEventListener('click',()=>{
 if(wifiList.querySelectorAll('.wifi-network').length>=10){
   wifiStatus.textContent='SSIDは最大10件です';return;
 }
 wifiRow({});wifiStatus.textContent='SSIDを入力して保存してください';
});
document.getElementById('wifiReload').addEventListener('click',wifiLoad);
// SETUP app mirror: use the same HAL and app-visibility persistence APIs.
const setupStatus=document.getElementById('setupStatus');
const setupTz=[
 ['BIT12','Baker Is. (UTC-12)'],['SST11','Midway Island (UTC-11)'],
 ['HST10','Honolulu (UTC-10)'],['AKST9','Alaska (UTC-9)'],
 ['PST8','Los Angeles (UTC-8)'],['MST7','Denver (UTC-7)'],
 ['CST6','Chicago (UTC-6)'],['EST5','New York (UTC-5)'],
 ['AST4','Halifax (UTC-4)'],['BRT3','S.Paulo (UTC-3)'],
 ['GST2','S.Georgia (UTC-2)'],['AZOT1','Azores (UTC-1)'],
 ['GMT0','London (UTC+0)'],['CET-1','Berlin (UTC+1)'],
 ['EET-2','Cairo (UTC+2)'],['MSK-3','Moscow (UTC+3)'],
 ['GST-4','Dubai (UTC+4)'],['PKT-5','Karachi (UTC+5)'],
 ['BST-6','Dhaka (UTC+6)'],['ICT-7','Bangkok (UTC+7)'],
 ['CST-8','Beijing (UTC+8)'],['JST-9','Tokyo (UTC+9)'],
 ['AEST-10','Sydney (UTC+10)'],['SBT-11','Noumea (UTC+11)'],
 ['NZST-12','Auckland (UTC+12)'],['FJT-13','Fiji (UTC+13)'],
 ['LINT-14','Line Islands (UTC+14)']];
const setupAppNames=[['ai_agent','AI.AGENT']];
async function setupSave(field,value,app){
 setupStatus.textContent='NVSへ保存中: '+field;
 try{
  const payload={field,value};if(app)payload.app=app;
  const response=await fetch('/api/stage1/setup',{method:'POST',
   headers:{'Content-Type':'application/json'},body:JSON.stringify(payload)});
  if(!response.ok)throw Error('HTTP '+response.status+': '+await response.text());
  const result=await response.json();
  const loaded=await setupLoad();
  if(loaded)setupStatus.textContent='NVSに保存しました。SDバックアップは別途同期'+
   (result.reboot_required?'。AI設定の実動作への反映には再起動が必要です。':'。');
 }catch(e){setupStatus.textContent='保存失敗: '+e.message;}
}
const wakeThreshold=document.getElementById('wakeThreshold');
const wakeThresholdDefault=document.getElementById('wakeThresholdDefault');
const wakeThresholdValue=document.getElementById('wakeThresholdValue');
const wakeThresholdSave=document.getElementById('wakeThresholdSave');
const wakeThresholdStatus=document.getElementById('wakeThresholdStatus');
function updateWakeThreshold(){
 wakeThreshold.disabled=wakeThresholdDefault.disabled||wakeThresholdDefault.checked;
 wakeThresholdValue.textContent=wakeThresholdDefault.checked?'モデル標準値':(Number(wakeThreshold.value)/100).toFixed(2);
}
wakeThreshold.addEventListener('input',updateWakeThreshold);
wakeThresholdDefault.addEventListener('change',updateWakeThreshold);
wakeThresholdSave.addEventListener('click',async()=>{
 const value=wakeThresholdDefault.checked?0:Number(wakeThreshold.value);
 wakeThresholdSave.disabled=true;wakeThresholdDefault.disabled=true;updateWakeThreshold();
 wakeThresholdStatus.textContent='NVSへ保存要求中…';
 try{
  const response=await fetch('/api/stage1/setup',{method:'POST',
   headers:{'Content-Type':'application/json'},body:JSON.stringify({field:'wake_threshold',value})});
  if(response.status!==202)throw Error('HTTP '+response.status+': '+await response.text());
  wakeThresholdStatus.textContent='保存完了を確認中…';
  for(let i=0;i<30;i++){
   await new Promise(resolve=>setTimeout(resolve,300));
   const res=await fetch('/api/stage1/setup?wake_threshold=1',{cache:'no-store'});
   if(!res.ok)throw Error('HTTP '+res.status);
   const d=await res.json();
   if(d.state===1)continue;
   if(d.state===2&&d.wake_threshold===value){
    wakeThresholdStatus.textContent='NVSに保存しました。次の待受処理で適用します。SDバックアップは別途同期します。';
    return;
   }
   throw Error('保存結果を確認できません');
  }
  wakeThresholdStatus.textContent='保存結果が未確認です。設定を再読み込みしてください。';
 }catch(e){wakeThresholdStatus.textContent='保存失敗または未確認: '+e.message;}
 finally{wakeThresholdDefault.disabled=false;wakeThresholdSave.disabled=false;updateWakeThreshold();}
});
const wakeModel=document.getElementById('wakeModel'),wakeModelSave=document.getElementById('wakeModelSave'),wakeModelStatus=document.getElementById('wakeModelStatus');
const microFields=document.getElementById('microFields'),microName=document.getElementById('microName'),microFile=document.getElementById('microFile'),microUpload=document.getElementById('microUpload'),microInfo=document.getElementById('microInfo');
const microDiagnostics=document.getElementById('microDiagnostics'),microDiagnosticText=document.getElementById('microDiagnosticText');
const wakeDiagnosticPage=document.querySelector('[data-settings-page="wakeword"]');
let wakeDiagBusy=false,wakeDiagWanted=false,wakeDiagRevision=0;
const microWavDownload=document.getElementById('microWavDownload'),microWavStatus=document.getElementById('microWavStatus');
let microWavBusy=false,microWavReady=false;
microWavDownload.addEventListener('click',async()=>{
 if(microWavBusy||!microWavReady||wakeModelSave.disabled||microUpload.disabled)return;
 microWavBusy=true;microWavDownload.disabled=true;microWavStatus.textContent='WAV取得中…';
 try{
  const r=await fetch('/api/stage1/wake-model/pcm.wav',{cache:'no-store'});
  if(!r.ok)throw Error('HTTP '+r.status+': '+await r.text());
  const blob=await r.blob();
  if(blob.size<=44)throw Error('音声がありません');
  const url=URL.createObjectURL(blob);
  const a=document.createElement('a');a.href=url;a.download='stackchan-detector-'+new Date().toISOString().replace(/[:.]/g,'-')+'.wav';
  document.body.append(a);a.click();a.remove();setTimeout(()=>URL.revokeObjectURL(url),1000);
  microWavStatus.textContent='取得完了：'+((blob.size-44)/32000).toFixed(2)+' 秒';
 }catch(e){microWavStatus.textContent='取得失敗: '+e.message;}
 finally{microWavBusy=false;microWavDownload.disabled=!microWavReady;pollWakeDiagnostics();}
});
function renderWakeDiagnostics(d){
 wakeDiagWanted=d.selected==='micro_wake_word'||d.active==='micro_wake_word';
 microDiagnostics.hidden=!wakeDiagWanted;
 microWavReady=d.active==='micro_wake_word'&&d.capture_available===true&&d.captured_samples>0;
 microWavDownload.disabled=microWavBusy||!microWavReady;
 if(!wakeDiagWanted)return;
 const fmt=(v,n=0)=>typeof v==='number'&&Number.isFinite(v)?v.toFixed(n):'—';
 const pct=v=>typeof v==='number'?fmt(v*100,1)+'%':'—';
 const db=v=>typeof v==='number'?fmt(v,1)+' dBFS':'—';
 const age=v=>typeof v==='number'?fmt(v)+' ms':'—';
 if(d.active!=='micro_wake_word'){
  microDiagnosticText.textContent='自作モデルは稼働していません：'+d.active+(d.boot_blocked?'（起動抑止中）':'');
  return;
 }
 microDiagnosticText.textContent=[
  '使用中：'+(d.micro_name||d.active)+' ／ 閾値：'+pct(d.threshold),
  '現在値：'+pct(d.score)+' ／ 5フレーム平均：'+pct(d.average)+' ／ 瞬間最大：'+pct(d.peak),
  '平均最大：'+pct(d.average_peak)+' ／ 待受準備完了後の平均最大：'+pct(d.armed_average_peak),
  'warmup残数：'+fmt(d.warmup_remaining)+' ／ 処理フレーム：'+fmt(d.frames)+' ／ リセット：'+fmt(d.resets),
  '入力音量：'+db(d.input_dbfs)+' ／ 最大入力音量：'+db(d.input_peak_dbfs)+' ／ 入力サンプル：'+fmt(d.input_samples),
  '最終入力：'+age(d.last_feed_age_ms)+' ／ 最終推論：'+age(d.last_invoke_age_ms),
  '推論時間：'+fmt(d.invoke_us/1000,2)+' ms ／ 最大：'+fmt(d.max_invoke_us/1000,2)+' ms',
  '検出回数：'+fmt(d.detections)+' ／ 最終検出：'+age(d.last_detection_age_ms),
  '検出音声：'+(d.capture_available===true?fmt(d.captured_samples/16000,2)+' 秒保持':d.capture_available===false?'バッファ確保不可':'—')
 ].join('\n');
}
async function pollWakeDiagnostics(){
 if(wakeDiagBusy||microWavBusy||!wakeDiagWanted||document.hidden||wakeDiagnosticPage.hidden||wakeModelSave.disabled||microUpload.disabled)return;
 wakeDiagBusy=true;
 const revision=wakeDiagRevision;
 try{
  const r=await fetch('/api/stage1/wake-model',{cache:'no-store'});
  if(!r.ok)throw Error('HTTP '+r.status);
  const d=await r.json();
  if(revision===wakeDiagRevision&&!document.hidden&&!wakeDiagnosticPage.hidden)renderWakeDiagnostics(d);
 }catch(e){
  if(revision===wakeDiagRevision)microDiagnosticText.textContent='診断情報の取得失敗: '+e.message;
 }finally{wakeDiagBusy=false;}
}
function renderWakeModel(d){
 ++wakeDiagRevision;
 renderWakeDiagnostics(d);
 wakeModel.value=d.selected;wakeModel.disabled=false;wakeModelSave.disabled=false;
 microFields.hidden=wakeModel.value!=='micro_wake_word';
 if(d.micro_registered&&!microName.value)microName.value=d.micro_name;
 microInfo.textContent=d.micro_registered?('登録済み：'+d.micro_name+'（'+d.micro_size+' B）'):'未登録';
 wakeModelStatus.textContent='選択中：'+d.selected+' ／ 使用中：'+d.active+(d.boot_blocked?' ／ 異常再起動のため自作モデル抑止中（保存で再試行）':'')+(d.reboot_required?' ／ 反映には再起動が必要です':'');
}
async function wakeModelLoad(){
 try{const r=await fetch('/api/stage1/wake-model',{cache:'no-store'});if(!r.ok)throw Error('HTTP '+r.status);renderWakeModel(await r.json());}
 catch(e){wakeModelStatus.textContent='モデル情報の取得失敗: '+e.message;}
}
wakeModel.addEventListener('change',()=>{microFields.hidden=wakeModel.value!=='micro_wake_word';});
wakeModelSave.addEventListener('click',async()=>{
 ++wakeDiagRevision;wakeModelSave.disabled=true;wakeModelStatus.textContent='保存中…';
 try{
  const r=await fetch('/api/stage1/wake-model',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({model:wakeModel.value})});
  if(!r.ok)throw Error('HTTP '+r.status+': '+await r.text());
  renderWakeModel(await r.json());
 }catch(e){wakeModelStatus.textContent='保存失敗: '+e.message;}
 finally{wakeModelSave.disabled=false;}
});
microUpload.addEventListener('click',async()=>{
 const label=microName.value.trim(),file=microFile.files[0];
 try{
  if(!label||!file)throw Error('呼びかけ名称と.tfliteファイルを指定してください。');
  if(new TextEncoder().encode(label).length>63)throw Error('呼びかけ名称は63バイト以内にしてください。');
  if(file.size<16||file.size>120*1024)throw Error('モデル容量は120KiB以内にしてください。');
  ++wakeDiagRevision;microUpload.disabled=true;microInfo.textContent='検証してFlashに登録しています…';
  const labelBytes=new TextEncoder().encode(label),bytes=new Uint8Array(1+labelBytes.length+file.size);
  bytes[0]=labelBytes.length;bytes.set(labelBytes,1);bytes.set(new Uint8Array(await file.arrayBuffer()),1+labelBytes.length);
  const r=await fetch('/api/stage1/wake-model/upload',{method:'POST',headers:{'Content-Type':'application/octet-stream'},body:bytes});
  if(!r.ok)throw Error('HTTP '+r.status+': '+await r.text());
  microFile.value='';renderWakeModel(await r.json());
 }catch(e){microInfo.textContent='登録失敗: '+e.message;}
 finally{microUpload.disabled=false;}
});
wakeModelLoad();
setInterval(pollWakeDiagnostics,1000);
window.addEventListener('hashchange',pollWakeDiagnostics);
document.addEventListener('visibilitychange',pollWakeDiagnostics);

const recordEls=Object.fromEntries(['Seconds','Start','Stop','Download','Discard','Progress','Time','Status'].map(k=>[k,document.getElementById('record'+k)]));
const recordApi='/api/stage1/wake-model/recording';
let recordState=null,recordBusy=false,recordPolling=null,recordNotice='';
function renderRecording(){
 const d=recordState||{},active=d.recording===true,ready=d.available===true;
 const n=Number(d.samples)||0,total=Number(d.target_samples)||0;
 recordEls.Seconds.disabled=recordBusy||active;
 recordEls.Start.disabled=recordBusy||active||d.can_start!==true;
 recordEls.Stop.disabled=recordBusy||!active;
 recordEls.Download.disabled=recordBusy||!ready;
 recordEls.Discard.disabled=recordBusy||!ready;
 recordEls.Progress.max=Math.max(1,total);recordEls.Progress.value=n;
 recordEls.Time.textContent=(n/16000).toFixed(1)+' / '+(total/16000).toFixed(1)+' 秒';
 const labels={recording:'録音中（ウェイクワードによる会話起動を一時停止）',complete:'録音完了',stopped:'停止しました',interrupted:'待受入力が中断されました',error:'検出器エラーで録音を停止しました',idle:d.can_start?'録音できます':'自作モデルの待受中に録音できます'};
 recordEls.Status.textContent=(recordNotice?recordNotice+' ／ ':'')+(labels[d.reason]||'録音状態を確認中')+(ready?'：WAV保存できます':'');
}
async function pollRecording(){
 if(recordBusy||document.hidden||(wakeDiagnosticPage.hidden&&!(recordState&&recordState.recording)))return;
 if(recordPolling)return recordPolling;
 recordPolling=(async()=>{
  try{const r=await fetch(recordApi,{cache:'no-store'});if(!r.ok)throw Error('HTTP '+r.status);recordState=await r.json();renderRecording();}
  catch(e){recordEls.Status.textContent='録音状態取得失敗: '+e.message;}
 })();
 try{await recordPolling;}finally{recordPolling=null;}
}
async function recordCommand(seconds){
 if(recordBusy)return;recordBusy=true;recordNotice='';renderRecording();
 try{
  if(recordPolling)await recordPolling;
  const r=await fetch(recordApi,{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({seconds})});
  if(!r.ok)throw Error('HTTP '+r.status+': '+await r.text());recordState=await r.json();
 }catch(e){recordNotice='操作失敗: '+e.message;}
 finally{recordBusy=false;renderRecording();pollRecording();}
}
recordEls.Start.addEventListener('click',()=>recordCommand(Number(recordEls.Seconds.value)));
recordEls.Stop.addEventListener('click',()=>recordCommand(0));
recordEls.Discard.addEventListener('click',()=>recordCommand(-1));
recordEls.Download.addEventListener('click',async()=>{
 if(recordBusy||!recordState||!recordState.available)return;
 recordBusy=true;recordNotice='WAV取得中…';renderRecording();
 try{
  if(recordPolling)await recordPolling;
  const r=await fetch(recordApi+'.wav',{cache:'no-store'});
  if(!r.ok)throw Error('HTTP '+r.status+': '+await r.text());
  const blob=await r.blob();if(blob.size<=44)throw Error('音声がありません');
  const url=URL.createObjectURL(blob),a=document.createElement('a');a.href=url;
  a.download='stackchan-training-'+new Date().toISOString().replace(/[:.]/g,'-')+'.wav';
  document.body.append(a);a.click();a.remove();setTimeout(()=>URL.revokeObjectURL(url),1000);
  recordNotice='WAV保存完了: '+((blob.size-44)/32000).toFixed(1)+'秒';
  recordState=null;
 }catch(e){recordNotice='取得失敗: '+e.message;}
 finally{recordBusy=false;renderRecording();pollRecording();}
});
setInterval(pollRecording,1000);
window.addEventListener('hashchange',pollRecording);
document.addEventListener('visibilitychange',pollRecording);
pollRecording();
const convGain=document.getElementById('convGain'),convVad=document.getElementById('convVad'),convAgc=document.getElementById('convAgc');
const convSave=document.getElementById('convSave'),convReset=document.getElementById('convReset'),convStatus=document.getElementById('convStatus');
const convResetButtons=[...document.querySelectorAll('[data-conv-reset]')];
let convLoaded=false;
function convMode(){return Number(convVad.value);}
function convDefaultVad(){return 1;}
function updateConvValues(){
 const g=Number(convGain.value),a=Number(convAgc.value);
 document.getElementById('convGainValue').textContent=(g>0?'+':'')+g+' dB';
 document.getElementById('convVadValue').textContent=['低','標準','高'][convMode()];
 document.getElementById('convAgcValue').textContent=a===0?'OFF':a+' / 4（最大＋'+a*3+' dB）';
}
function convEnable(enabled){
 [convGain,convVad,convAgc,convSave,convReset,...convResetButtons].forEach(el=>{el.disabled=!enabled;});
}
function resetConv(which){
 if(which==='all'||which==='gain')convGain.value='0';
 if(which==='all'||which==='vad')convVad.value=String(convDefaultVad());
 if(which==='all'||which==='agc')convAgc.value='0';
 updateConvValues();
 convStatus.textContent='初期値を選択しました。保存すると確定します。';
}
[convGain,convVad,convAgc].forEach(el=>el.addEventListener('input',updateConvValues));
convResetButtons.forEach(el=>el.addEventListener('click',()=>resetConv(el.dataset.convReset)));
convReset.addEventListener('click',()=>resetConv('all'));
async function readConv(){
 const res=await fetch('/api/stage1/setup?conversation_audio=1',{cache:'no-store'});
 if(!res.ok)throw Error('HTTP '+res.status);
 const d=await res.json();
 if(!Number.isInteger(d.gain_db)||d.gain_db < -12||d.gain_db > 12||!Number.isInteger(d.agc)||d.agc<0||d.agc>4||
    !Number.isInteger(d.vad_mode)||d.vad_mode<0||d.vad_mode>2)throw Error('設定値が不正です');
 return d;
}
function convApplied(){return 'ゲイン・AGCは送信音声から、VADは次回のGemini Live接続から適用します。';}
function renderConv(d){
 convGain.value=String(d.gain_db);convAgc.value=String(d.agc);convVad.value=String(d.vad_mode);
 updateConvValues();
}
async function loadConversation(){
 convEnable(false);convLoaded=false;
 try{const d=await readConv();renderConv(d);convLoaded=true;convStatus.textContent='読み込み完了。'+convApplied(d);}
 catch(e){convStatus.textContent='読み込み失敗: '+e.message;}
 finally{convEnable(convLoaded);}
}
convSave.addEventListener('click',async()=>{
 if(!convLoaded)return;
 const value={gain_db:Number(convGain.value),vad_mode:convMode(),agc:Number(convAgc.value)};
 convEnable(false);convStatus.textContent='NVSへ保存要求中…';
 try{
  const r=await fetch('/api/stage1/setup',{method:'POST',headers:{'Content-Type':'application/json'},
    body:JSON.stringify({field:'conversation_audio',value})});
  if(r.status!==202)throw Error('HTTP '+r.status+': '+await r.text());
  for(let i=0;i<30;i++){
   await new Promise(resolve=>setTimeout(resolve,300));
   const d=await readConv();if(d.state===1)continue;
   if(d.state!==2||d.gain_db!==value.gain_db||d.vad_mode!==value.vad_mode||d.agc!==value.agc)
    throw Error('保存結果を確認できません');
   renderConv(d);convStatus.textContent='NVSに保存しました。'+convApplied(d)+' SDバックアップは別途同期します。';return;
  }
  convStatus.textContent='保存結果が未確認です。再読み込みしてください。';
 }catch(e){convStatus.textContent='保存失敗または未確認: '+e.message;}
 finally{convEnable(convLoaded);}
});
const chargeEnabled=document.getElementById('chargeEnabled'),chargeLow=document.getElementById('chargeLow'),chargeHigh=document.getElementById('chargeHigh');
const chargeSave=document.getElementById('chargeSave'),chargeReload=document.getElementById('chargeReload'),chargeStatus=document.getElementById('chargeStatus');
let chargeLoaded=false,chargeBusy=false;
function chargeEnable(enabled){
 [chargeEnabled,chargeLow,chargeHigh,chargeSave].forEach(el=>{el.disabled=!enabled;});
 chargeReload.disabled=chargeBusy;
}
function validCharge(d){
 return typeof d.enabled==='boolean'&&Number.isInteger(d.low)&&Number.isInteger(d.high)&&
 d.low>=10&&d.low<=95&&d.high>=15&&d.high<=100&&d.high-d.low>=5;
}
async function readCharge(){
 const r=await fetch('/api/stage1/setup?charge_protection=1',{cache:'no-store'});
 if(!r.ok)throw Error('HTTP '+r.status);
 const d=await r.json();if(!validCharge(d))throw Error('設定値が不正です');return d;
}
function renderCharge(d){
 chargeEnabled.value=String(d.enabled);chargeLow.value=String(d.low);chargeHigh.value=String(d.high);
}
function chargeActual(d){
 return '充電許可状態: '+(d.applied===1?'許可':d.applied===0?'停止':'未確認');
}
async function loadCharge(){
 if(chargeBusy)return;
 chargeBusy=true;chargeEnable(false);chargeLoaded=false;
 try{
  const d=await readCharge();renderCharge(d);chargeLoaded=true;
  chargeStatus.textContent=(d.loaded?'設定読み込み完了。':'保存設定の読込異常。自動制御は停止中。再保存で復旧できます。')+chargeActual(d);
 }catch(e){chargeStatus.textContent='読込失敗: '+e.message;}
 finally{chargeBusy=false;chargeEnable(chargeLoaded);}
}
chargeReload.addEventListener('click',loadCharge);
chargeSave.addEventListener('click',async()=>{
 if(!chargeLoaded||chargeBusy)return;
 const value={enabled:chargeEnabled.value==='true',low:chargeLow.valueAsNumber,high:chargeHigh.valueAsNumber};
 if(!validCharge(value)){chargeStatus.textContent='再開10～95%、停止15～100%、上下限の差は5%以上にしてください。';return;}
 chargeBusy=true;chargeEnable(false);chargeStatus.textContent='NVSへ保存要求中…';
 try{
  const r=await fetch('/api/stage1/setup',{method:'POST',headers:{'Content-Type':'application/json'},
   body:JSON.stringify({field:'charge_protection',value})});
  if(r.status!==202)throw Error('HTTP '+r.status+': '+await r.text());
  for(let i=0;i<30;i++){
   await new Promise(resolve=>setTimeout(resolve,300));
   const d=await readCharge();if(d.state===1)continue;
   if(d.state!==2||!d.loaded||d.enabled!==value.enabled||d.low!==value.low||d.high!==value.high)
    throw Error('保存結果を確認できません');
   renderCharge(d);chargeStatus.textContent='NVS保存済み。次の有効な電源監視で適用します。SD同期は別途実行。';return;
  }
  chargeStatus.textContent='保存結果が未確認です。再読み込みしてください。';
 }catch(e){chargeStatus.textContent='保存失敗または未確認: '+e.message;}
 finally{chargeBusy=false;chargeEnable(chargeLoaded);}
});
const setupServerUrl=document.getElementById('setupServerUrl');
const setupServerSave=document.getElementById('setupServerSave');
const setupServerStatus=document.getElementById('setupServerStatus');
setupServerSave.addEventListener('click',async()=>{
 const value=setupServerUrl.value.trim();setupServerUrl.value=value;
 if(!setupServerUrl.reportValidity())return;
 if(!/^https?:\/\/[^\s/?#@]+\/?$/.test(value)){
  setupServerStatus.textContent='http:// または https:// で始まる、パスなしのURLを入力してください。';return;
 }
 setupServerSave.disabled=true;setupServerStatus.textContent='NVSへ保存中…';
 try{
  const response=await fetch('/api/stage1/setup',{method:'POST',
   headers:{'Content-Type':'application/json'},
   body:JSON.stringify({field:'server_base_url',value})});
  if(!response.ok)throw Error('HTTP '+response.status+': '+await response.text());
  const result=await response.json();
  await setupLoad();
  setupServerStatus.textContent='保存しました。SDバックアップは非同期です。本体を再起動すると新しい接続先を使用します。';
  if(!result.reboot_required)setupServerStatus.textContent+=' 再起動要求を確認できませんでした。';
 }catch(e){setupServerStatus.textContent='保存失敗: '+e.message;}
 finally{setupServerSave.disabled=false;}
});
function setupField(holder,field,label,options,value,app){
 const row=document.createElement('div');row.className='setup-row';
 const caption=document.createElement('label');caption.textContent=label;
 const select=document.createElement('select');
 for(const [entry,text] of options){
   const option=document.createElement('option');option.value=String(entry);
   option.textContent=text;select.append(option);
 }
 select.value=String(value);
 if(select.selectedIndex<0){
  const unknown=document.createElement('option');unknown.value=String(value);
  unknown.textContent='現在値: '+value+'（本体の保存値）';
  select.prepend(unknown);select.value=String(value);
 }
 caption.append(select);
 const button=document.createElement('button');button.type='button';button.textContent='保存';
 button.addEventListener('click',async()=>{
  button.disabled=true;
  try{
   const selected=select.value;
   const bool=selected==='true'?true:selected==='false'?false:null;
   const data=bool!==null?bool:
      (/^-?[0-9]+$/.test(selected)?Number(selected):selected);
   await setupSave(field,data,app);
  }finally{button.disabled=false;}
 });
 row.append(caption,button);holder.append(row);
}
function setupInfo(label,value){
 const row=document.createElement('div');row.className='setup-ro';
 const title=document.createElement('b');title.textContent=label;
 const text=document.createElement('span');text.textContent=value??'—';
 row.append(title,text);document.getElementById('setupInfoRows').append(row);
}
// The browser talks directly to the dedicated AI-Server endpoint. No management
// token reaches the firmware, its NVS/SD backup, or the conversation transport.
const geminiProfile=(()=>{
 const el=id=>document.getElementById(id);
 const deviceId=el('profileDeviceId'),url=el('profileUrl'),token=el('profileToken');
 const load=el('profileLoad'),save=el('profileSave'),model=el('profileModel'),voice=el('profileVoice');
 const state=el('profileState'),catalog=el('profileCatalogStatus'),detail=el('profileVoiceDetail');
 const urlKey='stackchan-ai-server-settings-url';
 let device='',loaded=null,busy=false,generation=0;
 try{url.value=localStorage.getItem(urlKey)||'';}catch{}
 function updateButtons(){
  url.disabled=token.disabled=busy;
  load.disabled=busy||!device||!url.value.trim()||!token.value.trim();
  save.disabled=model.disabled=voice.disabled=busy||!loaded;
 }
 function addOption(parent,value,label){
  const option=document.createElement('option');option.value=value;option.textContent=label;parent.append(option);
 }
 function resetChoices(){
  catalog.textContent=detail.textContent='';model.replaceChildren();voice.replaceChildren();
  addOption(model,'','共通設定に従う');addOption(voice,'','共通設定に従う');
 }
 function invalidate(){
  ++generation;loaded=null;resetChoices();
  state.textContent=device?'モデル・音声を取得してください。':'Device-Idを取得できません。';updateButtons();
 }
 function setDevice(id){
  // Do not substitute the display MAC or accept a user-supplied device ID.
  const valid=typeof id==='string'&&/^([0-9a-f]{2}:){5}[0-9a-f]{2}$/.test(id)?id:'';
  deviceId.textContent=valid||'取得できません';
  if(device!==valid){device=valid;invalidate();}else updateButtons();
 }
 function requestInfo(){
  if(!device||!token.value.trim())throw Error('Device-IdとSettings tokenを確認してください。');
  const base=new URL(url.value.trim());
  if(!['http:','https:'].includes(base.protocol)||base.username||base.password||base.search||base.hash)
   throw Error('管理画面URLにはHTTP/HTTPSのベースURLを入力してください。');
  if(!base.pathname.endsWith('/'))base.pathname+='/';
  const endpoint=new URL('api/device-gemini-profile',base);
  endpoint.searchParams.set('device_id',device);
  return{endpoint:endpoint.href,base:base.href,device,token:token.value.trim()};
 }
 async function request(info,method,body){
  const controller=new AbortController(),timer=setTimeout(()=>controller.abort(),20000);
  try{
   const r=await fetch(info.endpoint,{method,credentials:'omit',redirect:'error',cache:'no-store',signal:controller.signal,
    headers:{Authorization:'Bearer '+info.token,...(body?{'Content-Type':'application/json'}:{})},
    ...(body?{body:JSON.stringify(body)}:{})});
   if(!r.ok){
    const reasons={401:'Settings tokenを確認してください。',403:'AI-Serverの管理用Settings tokenが設定されていません。',404:'管理画面URLとAI-Serverの更新状況を確認してください。',409:'保存済みプロファイルを確認してください。',429:'認証試行が多すぎます。しばらく待ってください。'};
    throw Error(reasons[r.status]||('HTTP '+r.status));
   }
   return await r.json();
  }finally{clearTimeout(timer);}
 }
 function restore(select,value){
  if(value&&![...select.options].some(o=>o.value===value))addOption(select,value,value+'（設定済み・一覧外）');
  select.value=value||'';
 }
 function describeVoice(){
  const option=voice.selectedOptions[0];
  detail.textContent=option?(option.value&&option.parentElement.tagName==='OPTGROUP'?option.parentElement.label+'｜':'')+option.textContent:'';
 }
 function render(result){
  if(result.device_id!==device||!Array.isArray(result.voice_groups)||!Array.isArray(result.models)||!Array.isArray(result.fallback_models))
   throw Error('AI-Serverのプロファイル応答が不正です。');
  model.replaceChildren();voice.replaceChildren();
  addOption(model,'','共通設定に従う（'+(result.default_model||'未設定')+'）');
  addOption(voice,'','共通設定に従う（'+(result.default_voice||'未設定')+'）');
  const official=!result.catalog_error&&result.models.length>0;
  const ids=new Set((official?result.models.map(item=>item.id):result.fallback_models).filter(id=>typeof id==='string'&&id));
  for(const id of ids)addOption(model,id,id);
  for(const group of result.voice_groups){
   const optgroup=document.createElement('optgroup');optgroup.label=group.label;
   for(const [id,description] of group.voices)addOption(optgroup,id,id+' — '+description);
   voice.append(optgroup);
  }
  restore(model,result.gemini_model);restore(voice,result.gemini_voice);describeVoice();
  catalog.textContent=official?'Google公式一覧：'+ids.size+'種類（実際の会話動作は未確認）':'Google一覧を取得できないため固定一覧を表示しています。';
  if(result.provider!=='gemini')catalog.textContent+=' 現在のProviderはGeminiではありません。Gemini使用時に反映されます。';
 }
 async function run(action){
  if(busy)return false;
  busy=true;const current=++generation;updateButtons();
  try{return await action(current);}
  catch(error){if(current===generation)state.textContent='操作失敗：'+error.message;return false;}
  finally{busy=false;updateButtons();}
 }
 url.addEventListener('input',invalidate);token.addEventListener('input',invalidate);
 voice.addEventListener('change',describeVoice);
 load.addEventListener('click',()=>run(async current=>{
  loaded=null;resetChoices();state.textContent='AI-Serverから取得中…';
  const info=requestInfo(),result=await request(info,'GET');
  if(current!==generation)return false;
  render(result);loaded=info;
  try{localStorage.setItem(urlKey,info.base);}catch{}
  state.textContent='選択すると、この端末のプロファイルだけを変更できます。';return true;
 }));
 save.addEventListener('click',()=>run(async current=>{
  if(!loaded)return false;
  const info=loaded,selection={gemini_model:model.value,gemini_voice:voice.value};
  state.textContent='AI-Serverへ保存中…';
  const result=await request(info,'PUT',selection);
  if(current!==generation)return false;
  if(!result.ok)throw Error('保存結果を確認できませんでした。');
  state.textContent='保存しました。新しい会話セッション・再接続後に反映されます。';return true;
 }));
 updateButtons();
 return {setDevice};
})();
async function setupLoad(){
 setupStatus.textContent='本体SETUPの設定を読み込み中…';
 try{
  const response=await fetch('/api/stage1/setup',{cache:'no-store'});
  if(!response.ok)throw Error('HTTP '+response.status+': '+await response.text());
  const d=await response.json();
  geminiProfile.setDevice(d.device_id);
  const device=document.getElementById('setupDeviceFields');device.replaceChildren();
  const audio=document.getElementById('setupAudioFields');audio.replaceChildren();
  const ai=document.getElementById('setupAiFields');ai.replaceChildren();
  const apps=document.getElementById('setupAppFields');apps.replaceChildren();
  document.getElementById('setupInfoRows').replaceChildren();
  setupField(device,'brightness','画面の明るさ',[1,15,30,45,60,75,90,100].map(n=>[n,n+'%']),d.brightness);
  setupField(audio,'volume','スピーカー音量',Array.from({length:21},(_,i)=>[i*5,i*5+'%']),d.volume);
  setupField(device,'timezone','タイムゾーン',setupTz,d.timezone);
  setupField(ai,'idle_movement','待機中のランダム動作',[[0,'なし'],[1,'少なめ'],[2,'普通'],[3,'多め']],d.idle_movement);
  setupField(ai,'start_ai_on_boot','起動時にAIを自動開始',[[false,'無効'],[true,'有効']],d.start_ai_on_boot);
  const threshold=d.wake_threshold;
  const thresholdValid=Number.isInteger(threshold)&&(threshold===0||(threshold>=40&&threshold<=90));
  wakeThresholdDefault.disabled=!thresholdValid;
  wakeThresholdSave.disabled=!thresholdValid;
  if(thresholdValid){
   wakeThresholdDefault.checked=threshold===0;
   wakeThreshold.value=String(threshold===0?55:threshold);
  }
  updateWakeThreshold();
  wakeThresholdStatus.textContent=thresholdValid?'保存済み設定を読み込みました':'感度設定を読み込めません';
  setupServerUrl.value=d.server_base_url||'';
  setupServerSave.disabled=false;
  if(d.app_visibility_loaded){
   for(let i=0;i<setupAppNames.length;i++){
    const [key,label]=setupAppNames[i];
    setupField(apps,'app_visibility',label,[[false,'非表示'],[true,'表示']],Boolean(d.app_visibility_mask&(1<<i)),key);
   }
  }else{apps.textContent='NVSからアプリ表示設定を読み込めません。編集を無効にしました。';}
  setupInfo('ファームウェア',d.firmware_version);
  setupInfo('Wi-Fi MAC',d.mac);
  setupInfo('バッテリー',d.battery+'%'+(d.charging?'（充電中）':''));
  setupStatus.textContent=d.sd_pending?'読み込み完了 / SDバックアップ同期待ち':'読み込み完了';
  return true;
 }catch(e){geminiProfile.setDevice('');setupStatus.textContent='読込失敗: '+e.message;return false;}
}
document.getElementById('setupReload').addEventListener('click',setupLoad);
const logPage=document.getElementById('logPage'),logEntries=document.getElementById('logEntries');
const logScroll=document.getElementById('logScroll');
const logStatus=document.getElementById('logStatus'),logStorage=document.getElementById('logStorage');
const logDownload=document.getElementById('logDownload');
const logGroups=[...logPage.querySelectorAll('[data-log-group]')];
const speechNames={conversation:'会話',weather_change:'天気変化',monologue:'自動発話',sleep_talk:'寝言',snore:'いびき',startup:'起動時の案内',test:'読み上げテスト',
 morning:'起床時の挨拶',bedtime:'就寝時の挨拶',wake_word:'ウェイク時の挨拶',wake_reply:'呼びかけへの返事',touch:'操作時の発話',timer:'タイマー',
 dream_remark:'夢の話',conversation_remark:'さっきの話のひと言',drowsy_reply:'昼寝前の発話',
 interrupt_reply:'割り込み時の発話',low_battery:'電池残量の案内'};
const speechResults={playback_completed:'完了',transport_closed:'切断',error:'失敗',server_error:'失敗',
 timeout:'タイムアウト',send_failed:'失敗',queue_failed:'失敗',greeting_retry_timeout:'タイムアウト',
 no_audio:'失敗（音声なし）',network_error:'通信失敗',network_disconnected:'通信切断',playback_failed:'再生失敗',
 skipped_no_recent_conversation:'見送り（会話データなし）'};
const skippedSpeech=new Set(['skipped_overlap','suppressed_quiet','busy_or_unavailable','timed_out_waiting_for_idle','skipped_dependency']);
const sessionCategories=new Set(['会話','発話・表情','接続','音声']);
const liveStates=new Set(['connecting','listening','speaking','notifying']);
const trackingNames={search:'音源・人物探索',body:'身体追従',face:'顔追従',paused:'一時停止'};
let logGroup='events',logReading=null,logDownloading=false,logPrevious='';
function logTime(event){
 return event.timestamp?new Date(event.timestamp*1000).toLocaleString('ja-JP'):'起動から '+(event.uptime_ms/1000).toFixed(1)+'秒';
}
function logGroupRow(event,label='',kind=''){
 return {events:[event],label,kind,result:'',turns:0};
}
// Managed lifecycle records use exact IDs, not timing-based association.
// Keep pre-migration history and detailed legacy records readable.
const lifecycleNames=['','手動睡眠要求','天気変化','さっきの話のひと言','独り言','挨拶','寝言','いびき','夢の感想','昼寝前の発話','音声テスト','会話','呼びかけへの返事','通知','返事音源準備','昼寝','夜間睡眠','起床','小芝居','ジェスチャー','人物探索','顔追従','目線そらし','ランダム首振り','ランダム表情','タッチ反応','RGBテスト','設定QR','低バッテリー','IMU揺れ反応'];
// Identity is per boot, not just per numeric generation. Old archives can
// contain the same ID after restarting, including a partial first session.
function logEpochs(events){
 const epochs=new Map();let epoch=0,last=null;
 for(const event of events){
  if(event.category==='起動'||(last!==null&&event.uptime_ms<last))++epoch;
  epochs.set(event,epoch);last=event.uptime_ms;
 }
 return epochs;
}
function managedDetailId(message){
 // Only IDs in the fixed log prefix are metadata. Never parse an ID-like
 // substring inside the model's text, wake-reply phrase or weather payload.
 const id=message.match(/^\[SPEECH\] kind=\w+ phase=\w+ managed_id=(\d+)\b/)?.[1]||
  message.match(/^\[(?:WEATHER_CHANGE|WAKE_REPLY|THEATRE|NAP)\] phase=\w+ managed_id=(\d+)\b/)?.[1]||
  message.match(/^\[SERVO_(?:FAULT|STALL)\] event_id=(\d+) type=\d+ rev=\d+ id=\d+\b/)?.[1]||
  (message.startsWith('Wake word detected:')?message.match(/\(state: \d+\) managed_id=(\d+)$/)?.[1]:null);
 return id&&id!=='0'?id:null;
}
function groupLifecycleRecord(event, groups, managed, epochs){
 const match=event.message.match(/^\[(?:SERVO_)?EVENT\] phase=(\w+) event_id=(\d+) parent_id=(\d+) type=(\d+) result=(\w+) elapsed_ms=(\d+)/);
 if(!match)return false;
 const [,phase,id,parent,type,result,elapsed]=match;
 const key=epochs.get(event)+':'+id;
 let entry=managed.get(key);
 if(!entry){
  entry=logGroupRow(event,lifecycleNames[Number(type)]||'イベント','lifecycle');
  entry.lifecycleId=id;entry.lifecycleType=Number(type);entry.parentId=parent;
  groups.push(entry);managed.set(key,entry);
 }else entry.events.push(event);
 if(phase==='start')entry.result='実行中';
 if(phase==='end'){
  entry.result=({completed:'完了',failed:'失敗',canceled:'中断',timeout:'タイムアウト',skipped:'見送り'})[result]||result;
  entry.result+=' '+(Number(elapsed)/1000).toFixed(1)+'秒';
  managed.delete(key);
 }else if(phase==='stopping')entry.result='停止確認中';
 return true;
}
// Retain the established legacy display (turn counts, nap schedule, cache
// preparation sections). Join new lifecycle rows only on an explicit ID.
// Unidentified old log entries keep their existing interpretation.
function reconcileLifecycleGroups(groups,epochs){
 const keyFor=(event,id)=>epochs.get(event)+':'+id;
 const lifecycle=new Map(),anchors=new Map(),legacy=[];
 for(const group of groups){
  if(group.lifecycleId)lifecycle.set(keyFor(group.events[0],group.lifecycleId),group);
  else if(!group.merged){legacy.push(group);legacy.push(...(group.cacheGroups||[]));}
 }
 // A wake reply or wake greeting is a child of the same conversation, not
 // another conversation turn. Other dependencies retain their own rows.
 function root(key){
  const child=lifecycle.get(key);
  if(child&&[5,12].includes(child.lifecycleType)&&child.parentId!=='0'){
   const parent=keyFor(child.events[0],child.parentId);
   if(lifecycle.get(parent)?.lifecycleType===11)return parent;
  }
  return key;
 }
 function combine(target,source){
  if(target===source)return;
  target.events=[...new Set([...target.events,...source.events])].sort((a,b)=>
   epochs.get(a)-epochs.get(b)||a.sequence-b.sequence);
  source.merged=true;
 }
 const detailKey=event=>{
  const id=managedDetailId(event.message);return id?root(keyFor(event,id)):null;
 };
 for(const group of legacy){
  const keys=new Set(group.events.map(detailKey).filter(Boolean));
  if(!keys.size)continue;
  const key=keys.values().next().value;
  if(keys.size>1){
   // Keep the first execution as the legacy row's anchor. Late details
   // carrying other IDs belong only to their exact lifecycle (even after end).
   // If its lifecycle has aged out, retain a separate partial row for that ID.
   const detached=new Map(),kept=[];
   for(const event of group.events){
    const other=detailKey(event);
    if(!other||other===key){kept.push(event);continue;}
    const exact=lifecycle.get(other);
    if(exact){
     exact.events.push(event);
    }else{
     let partial=detached.get(other);
     if(!partial){
      const kind=event.message.match(/^\[SPEECH\] kind=(\w+)/)?.[1]||'';
      partial=logGroupRow(event,speechNames[kind]||'発話（表示分）',kind);
      partial.result='表示分';
      detached.set(other,partial);groups.push(partial);legacy.push(partial);
     }else partial.events.push(event);
    }
   }
   group.events=kept;
   // A late result may have set the wrong legacy status. The exact lifecycle
   // is authoritative when available; don't reuse the mixed row's outcome.
   group.result=lifecycle.get(key)?.result||'表示分';
  }
  const previous=anchors.get(key);
  if(previous&&previous!==group){
   // A conversation row carries turn count and cached-reply sections;
   // prefer it when another partial row refers to that same exact event.
   const primary=group.kind==='conversation'&&previous.kind!=='conversation'?group:previous;
   const other=primary===group?previous:group;
   combine(primary,other);anchors.set(key,primary);
  }else anchors.set(key,group);
 }
 for(const [key,group] of lifecycle){
  const ownerKey=root(key),owner=anchors.get(ownerKey)||lifecycle.get(ownerKey);
  if(!owner||owner===group)continue;
  combine(owner,group);
  if(group.lifecycleType===12&&group.result.startsWith('完了'))owner.wakeReplyPlayed=true;
  if(ownerKey===key&&(!owner.result||owner.result==='進行中'))owner.result=group.result;
 }
 for(const group of groups)if(!group.merged)
  group.events.sort((a,b)=>epochs.get(a)-epochs.get(b)||a.sequence-b.sequence);
 return groups.filter(group=>!group.merged);
}
function groupNormalLogs(events){
 const groups=[],finishedSpeech=new Map(),managed=new Map(),epochs=logEpochs(events);
 let active=null,theatre=null,scheduled=null,boot=null,tail=null,nap=null,napSchedule=null,gazeConversation=null;
 let replyCache=null,wakePrelude=false,pendingWake=null;
 let pendingReplyCaches=[];
 const attachReplyCaches=group=>{
  if(!group||!pendingReplyCaches.length)return;
  (group.cacheGroups??=[]).push(...pendingReplyCaches);
  for(const cache of pendingReplyCaches)cache.merged=true;
  pendingReplyCaches=[];
 };
 const push=(event,label,kind)=>{const group=logGroupRow(event,label,kind);groups.push(group);return group;};
 const merge=(from,into)=>{into.events.unshift(...from.events);from.merged=true;};
 const closeAt=(group,eventTime)=>{group.closedAt=eventTime;tail=group;};
 const follows=(event,group)=>group?.closedAt!==undefined && event.uptime_ms>=group.closedAt &&
  event.uptime_ms-group.closedAt<=3000;
 const finish=(result,eventTime)=>{
  if(!active)return;
  active.result=active.result||result;
  closeAt(active,eventTime);
  if(active.kind!=='conversation'&&active.kind!=='boot')finishedSpeech.set(active.kind,active);
  active=null;
 };
 for(const event of events){
  if(active?.endedAt!==undefined&&event.uptime_ms-active.endedAt>3000)finish('終了',active.endedAt);
  const text=event.message;
  if(groupLifecycleRecord(event,groups,managed,epochs))continue;
  if(event.category==='起動'){
   managed.clear();
   if(nap){nap.result='終了記録なし';nap=null;}
   if(napSchedule){napSchedule.result='再起動';napSchedule=null;}
   gazeConversation=null;
   if(pendingWake){pendingWake.result='再起動';pendingWake=null;}
   wakePrelude=false;
   if(replyCache){replyCache.result='再起動';replyCache=null;}
   pendingReplyCaches=[];
   finish('終了',event.uptime_ms);
   boot=active=push(event,'起動','boot');
   continue;
  }
  const gazePhase=text.match(/^\[GAZE\] phase=(started|ended)\b/)?.[1];
  if(gazePhase){
   const conversation=active?.kind==='conversation'?active:
    tail?.kind==='conversation'&&follows(event,tail)?tail:null;
   let owner=(gazePhase==='ended'&&gazeConversation)||conversation;
   if(owner)owner.events.push(event);
   else{
    owner=push(event,'会話（表示分）','conversation');
    if(!active)active=owner;
   }
   gazeConversation=gazePhase==='started'?owner:null;
   continue;
  }
  const napPhase=text.match(/^\[NAP\] phase=(\w+)/)?.[1];
  if(napPhase){
   if(napPhase==='scheduled'||napPhase==='deferred'||napPhase==='reset'){
    if(napPhase==='scheduled'){
     if(napSchedule)napSchedule.result='終了記録なし';
     napSchedule=push(event,'昼寝抽選','nap');
    }else if(napSchedule)napSchedule.events.push(event);
    else napSchedule=push(event,'昼寝抽選','nap');
    napSchedule.result=napPhase==='scheduled'?'予定':napPhase==='deferred'?'保留':'リセット';
    if(napPhase==='reset')napSchedule=null;
   }else if(napPhase==='draw_missed'){
    const chance=text.match(/\bchance=(\d+)/)?.[1];
    const draw=push(event,'昼寝抽選','nap');
    if(napSchedule){merge(napSchedule,draw);napSchedule=null;}
    draw.result=chance?'外れ（確率'+chance+'%）':'外れ';
   }else{
    if(napPhase==='draw_won'||napPhase==='preparing'||!nap){
     if(nap)nap.result='終了記録なし';
     nap=push(event,'昼寝','nap');
     if(napPhase==='draw_won'&&napSchedule){merge(napSchedule,nap);napSchedule=null;}
    }else nap.events.push(event);
    if(napPhase==='woke'||napPhase==='canceled'){
     nap.result=napPhase==='woke'?'起床':'中断';
     nap=null;
    }
   }
   continue;
  }
  const skit=text.match(/^\[THEATRE\] phase=(started|ended) (?:managed_id=\d+ )?name=(.*)$/);
  if(skit){
   if(skit[1]==='started')finish('終了記録なし',event.uptime_ms);
   if(skit[1]==='ended'&&theatre&&theatre.label===skit[2]){
    theatre.events.push(event);theatre.result='終了';closeAt(theatre,event.uptime_ms);theatre=null;
   }else{
    if(theatre)theatre.result='終了';
    const scene=push(event,skit[2],'theatre');
    if(skit[1]==='started')theatre=scene;
    else{scene.result='終了';closeAt(scene,event.uptime_ms);theatre=null;}
   }
   continue;
  }
  const cachePhase=text.match(/^\[WAKE_REPLY\] phase=(\w+)/)?.[1];
  if(cachePhase){
   const begin=cachePhase==='started'||cachePhase==='save_started';
   if(begin||!replyCache){
    if(replyCache)replyCache.result='終了記録なし';
    replyCache=push(event,'呼びかけ返事キャッシュ','wake_reply_cache');
    pendingReplyCaches.push(replyCache);
   }else replyCache.events.push(event);
   if(!begin){
    replyCache.result=({generated:'PSRAM生成完了・SD保存待ち',saved:'SD保存完了',loaded:'読込完了',
     canceled:'生成中断',failed:'生成失敗',save_failed:'SD保存失敗・音源保持',save_deferred:'SD保存保留'})[cachePhase]||cachePhase;
    if(text.includes(' superseded=1'))replyCache.result+='（旧設定）';
    replyCache.closedAt=event.uptime_ms;
    replyCache=null;
   }
   continue;
  }
  if(text.startsWith('[WEATHER_CHANGE] phase=')){
   const owner=active?.kind==='weather_change'?active:finishedSpeech.get('weather_change');
   if(owner&&(owner===active||follows(event,owner)))owner.events.push(event);
   else{
    const partial=push(event,'天気変化（表示分）','weather_change');
    partial.result='発話要求';closeAt(partial,event.uptime_ms);
   }
   continue;
  }
  // Text is a detail of its exact managed event, never a new speech start.
  const spoken=text.match(/^\[SPEECH\] kind=(\w+) phase=subtitle managed_id=(\d+) text=/);
  if(spoken){
   const owner=managed.get(epochs.get(event)+':'+spoken[2]);
   if(owner){owner.events.push(event);continue;}
  }
  const speech=text.match(/^\[SPEECH\] kind=(\w+) phase=(\w+)/);
  if(speech){
   const [,kind,phase]=speech;
   const manual=text.includes(' trigger=manual');
   const label=kind==='monologue'&&manual?'独り言テスト':speechNames[kind]||'発話';
   if(kind==='monologue'&&phase==='scheduled'){
    scheduled=push(event,label,kind);scheduled.result='予定';continue;
   }
   if(skippedSpeech.has(phase)){
    const skipped=push(event,label,kind);skipped.result='見送り';
    if(phase==='skipped_dependency'){
     const reason=text.match(/\breason=(\w+)/)?.[1];
     const reasons={parent_failed:'先行発話失敗',parent_canceled:'先行発話中断',parent_timeout:'先行発話タイムアウト',
      parent_not_started:'先行発話未開始',parent_skipped:'先行発話見送り',presentation_timeout:'字幕待ちタイムアウト',
      request_timeout:'発話要求タイムアウト',quiet:'お黙りモード',reset:'リセット',interrupted:'割り込み',missing_payload:'文言なし'};
     skipped.result+='（'+(reasons[reason]||reason||'後続イベント終了')+'）';
    }
    if(kind==='monologue'&&!manual&&scheduled){merge(scheduled,skipped);scheduled=null;}
    continue;
   }
   if(kind==='wake_reply'||kind==='wake_word'||kind==='interrupt_reply'){
    if(pendingWake){
     if(phase==='interrupt_sleep_sound'&&active&&active.kind!=='conversation'){
      pendingWake.events.push(event);continue;
     }
     finish('中断',event.uptime_ms);active=pendingWake;pendingWake=null;
    }
    if(active?.kind==='conversation'||kind==='wake_reply'){
     if(active?.kind!=='conversation'){
      finish('終了',event.uptime_ms);active=push(event,'会話（表示分）','conversation');
     }else active.events.push(event);
     if(phase==='queued'||phase==='queued_before_listening'||phase==='queued_after_interruption'||
        phase==='interrupt_sleep_sound')wakePrelude=true;
     // Local wake reply is a conversation prelude, not a response turn.
     // Older firmware's IDLE handoff is still supported in saved logs.
     if(phase==='handoff_to_listening'||(kind==='wake_reply'&&(phase.startsWith('canceled')||
      ['timeout','network_error','network_disconnected','playback_failed','no_audio'].includes(phase))))wakePrelude=false;
     if(kind==='wake_reply'&&phase==='playback_completed')active.wakeReplyPlayed=true;
     continue;
    }
   }
   if(kind==='conversation'&&phase==='wake_connected'){
    if(active?.kind==='conversation')active.events.push(event);
    else if(pendingWake)pendingWake.events.push(event);
    continue;
   }
   const previous=finishedSpeech.get(kind);
   if(active?.kind!==kind&&phase!=='queued'&&phase!=='scheduled'&&follows(event,previous)){
    previous.events.push(event);continue;
   }
   if(active?.kind!==kind||(phase==='queued'&&(active.queued||active.result))){
    finish(active?.kind==='boot'?'完了':'中断',event.uptime_ms);active=push(event,label,kind);
    if(kind==='startup'&&boot){merge(boot,active);boot=null;}
   }else active.events.push(event);
   if(phase==='queued')active.queued=true;
   if(kind==='monologue'&&phase==='requested'){
    if(manual)active.label=label;
    else if(scheduled){merge(scheduled,active);scheduled=null;}
   }
   const outcome=speechResults[phase]||(phase.startsWith('canceled')?'中断':'');
   if(outcome){active.result=outcome;active.endedAt=event.uptime_ms;}
   continue;
  }
  if(text.startsWith('Wake word detected:')){
   if(active?.kind==='conversation')active.events.push(event);
   else if(pendingWake)pendingWake.events.push(event);
   else if(active&&active.kind!=='boot'&&!active.result){
    // A wake word interrupts standalone speech. Finish that speech's own
    // record before attaching the next greeting/connection to the conversation.
    pendingWake=push(event,'会話','conversation');
   }else{
    finish(active?.kind==='boot'?'完了':'中断',event.uptime_ms);
    active=push(event,'会話','conversation');
   }
   attachReplyCaches(pendingWake||active);
   continue;
  }
  const transition=text.match(/^State: (\w+) -> (\w+)/);
  if(transition){
   const [,from,to]=transition;
   if(pendingWake&&from==='idle'&&liveStates.has(to)){
    finish('中断',event.uptime_ms);active=pendingWake;pendingWake=null;
   }
   if(wakePrelude&&active?.kind==='conversation'){
    active.events.push(event);
    continue;
   }
   if(!active&&liveStates.has(to)&&(from==='idle'||liveStates.has(from))){
    active=push(event,from==='idle'?'会話':'会話（表示分）','conversation');
   }else if(active)active.events.push(event);
   else if(follows(event,tail))tail.events.push(event);
   else if(to==='starting'||to==='activating')boot=active=push(event,'起動（表示分）','boot');
   else continue;
   if(!active)continue;
   if(active.kind==='conversation'&&to==='speaking')++active.turns;
   if(to==='idle'||to==='wifi_configuring'){
    finish(active.kind==='boot'?'完了':'終了',event.uptime_ms);
    wakePrelude=false;
   }
   continue;
  }
  if(sessionCategories.has(event.category)){
   // 状態復帰や通信の診断は、進行中か直前に終わったイベントの詳細にする。
   const owner=active||theatre||(follows(event,tail)?tail:null);
   if(owner)owner.events.push(event);
  }else{
   push(event);
  }
 }
 if(pendingWake&&pendingWake.events.length)pendingWake.result='会話開始待ち';
 return reconcileLifecycleGroups(groups,epochs);
}
// Keep the full chronological records in SD and the API. In the browser,
// routine transport/PCM internals are a second level of detail, not separate
// events or a wall of repeated progress lines. Failures remain directly visible.
function normalLogDiagnostic(entry){
 const message=entry.message;
 if(/^\[TTS_(?:PCM_)?DIAG\]/.test(message))
  return /\bphase=(?:completed|playback_drained|tts_stop)\b/.test(message)&&
   !/\b(?:drop|outside|fail|stale)=[1-9]\d*/.test(message);
 if(/^\[SPEECH\] kind=\w+ phase=(?:sent|tts_start|tts_stop|server_stream_completed)\b/.test(message))return true;
 if(/^\[SPEECH\] kind=\w+ phase=requested (?:managed_id=\d+ )?trigger=automatic transport=ws12800$/.test(message))return true;
 if(/^WebSocket handshake done,|^Websocket disconnected \(requested\)/.test(message))return true;
 return false;
}
function groupServoLogs(events){
 const groups=[],managed=new Map(),epochs=logEpochs(events);
 let tracking=null,normal=null,gaze=null,lastUptime=null,sensorRow=null;
 const outcomes={completed:'完了',canceled:'中断',stall:'過負荷保護',interrupted:'中断',replaced:'別動作へ移行'};
 const priority={completed:0,replaced:1,canceled:2,interrupted:2,stall:3};
 const periodic=/^\[SERVO_(?:CYCLE|DISPATCH|UART|IO|RX_RESYNC|BUS|WRITE_RATE|WRITE_ACK|RX_HEADER|RX_LAST|STALL_BUS)\]/;
 function finishNormal(){
  const result=normal.outcome||'completed';
  normal.result=normal.partial?'表示分・'+outcomes[result]:outcomes[result];
  if(normal.held&&result==='completed')normal.result=normal.partial?'表示分・指令終了（保持）':'指令終了（保持）';
  normal=null;
 }
 for(const event of events){
  if(lastUptime!==null&&event.uptime_ms<lastUptime){managed.clear();sensorRow=null;}
  lastUptime=event.uptime_ms;
  const text=event.message;
  if(text.startsWith('[SENSOR] ')){
   sensorRow=logGroupRow(event,'照度・カメラ','sensor');sensorRow.sample=text.match(/\bms=(\d+)/)?.[1];groups.push(sensorRow);continue;
  }
  if(text.startsWith('[SENSOR_VISION] ')){
   const key=text.match(/\bsample_ms=(\d+)/)?.[1];
   if(sensorRow&&key&&sensorRow.sample===key)sensorRow.events.push(event);
   else groups.push(logGroupRow(event,'人物検知・センサー','sensor'));
   continue;
  }
  if(groupLifecycleRecord(event,groups,managed,epochs))continue;
  // Faults have their own captured identity. Never use the open motion or
  // tracking row to guess their owner; old unidentified faults stay separate.
  if(/^\[SERVO_(?:FAULT|STALL|TX_FAIL|BUS_ERROR|RX_ERROR|STALL_READ_ERROR|UART_ERROR)\]/.test(text)){
   const identity=text.match(/^\[SERVO_(?:FAULT|STALL)\] event_id=(\d+) type=(\d+) rev=(\d+) id=(\d+)\b/);
   const label=identity&&identity[1]!=='0'?(lifecycleNames[Number(identity[2])]||'サーボ動作'):'サーボ異常（動作未特定）';
   const fault=logGroupRow(event,label,'servo_fault');fault.result='異常あり';groups.push(fault);continue;
  }
  const gazePhase=text.match(/^\[SERVO_GAZE\] phase=(start|hold|return|end)\b/)?.[1];
  if(gazePhase){
   if(gazePhase==='start'||!gaze){
    if(gaze)gaze.result='終了記録なし';
    gaze=logGroupRow(event,gazePhase==='start'?'目そらしサーボ':'目そらしサーボ（表示分）','gaze_motion');
    groups.push(gaze);
   }else gaze.events.push(event);
   if(gazePhase==='end'){
    const result=text.match(/\bresult=(\w+)/)?.[1];
    gaze.result=result==='timeout'?'タイムアウト':outcomes[result]||'終了';
    gaze=null;
   }
   continue;
  }
  const motion=text.match(/^\[SERVO_MOTION\] phase=(start|retarget|end) id=(\d+)/);
  if(motion){
   const [,phase,id]=motion;
   // A new start for an already-open axis proves an earlier end marker
   // was lost. Do not leave every later idle movement in that old row.
   if(phase==='start'&&normal?.axes.has(id)&&normal.axes.size===1){
    normal.result='終了記録なし';normal=null;
   }
   if(!normal){
    normal=logGroupRow(event,phase==='start'?'通常サーボ動作':'通常サーボ動作（表示分）','normal_motion');
    normal.axes=new Set();normal.partial=phase!=='start';groups.push(normal);
   }else normal.events.push(event);
   if(phase==='end'){
    const outcome=text.match(/\bresult=(\w+)/)?.[1]||'completed';
    if(!normal.axes.has(id))normal.partial=true;
    if((priority[outcome]??0)>=(priority[normal.outcome]??0))normal.outcome=outcomes[outcome]?outcome:'completed';
    if(text.includes('cleanup=torque_held'))normal.held=true;
    normal.axes.delete(id);
    if(!normal.axes.size)finishNormal();
   }else normal.axes.add(id);
   continue;
  }
  const marker=text.match(/^\[TRACK_PHASE\] phase=(\w+)/)?.[1];
  const inferred=text.startsWith('Track face=')?'face':/^Track body[ =]/.test(text)?'body':
   /^(DOA angle=|\[PERSON_SEARCH\] restart:|\[SWEEP_START\])/.test(text)?'search':'';
  const phase=marker==='started'?'search':marker||(!tracking?.hasMarker?inferred:'');
  if(marker==='started'&&tracking){tracking.result='終了';tracking=null;}
  // Attribute ordinary-motion diagnostics to its open session, without
  // swallowing tracking phase markers or creating periodic idle rows.
  if(normal&&!marker&&!inferred){
   const axis=text.match(/\bid=(\d+)/)?.[1];
   const trackingDetail=/^\[(?:TRACK_|SWEEP_|PERSON_SEARCH\]|FACE_PITCH_SEARCH\])/.test(text);
   if(!tracking||!trackingDetail&&!periodic.test(text)&&(!axis||normal.axes.has(axis))){
    normal.events.push(event);continue;
   }
  }
  if(!tracking){
   if(!trackingNames[phase]){
    if(!periodic.test(text))groups.push(logGroupRow(event));
    continue;
   }
   tracking=logGroupRow(event,marker==='started'?'人物追従':'人物追従（表示分）','tracking');
   tracking.sections=[];groups.push(tracking);
  }else tracking.events.push(event);
  if(marker)tracking.hasMarker=true;
  if(trackingNames[phase]&&tracking.sections.at(-1)?.phase!==phase){
   tracking.sections.push({phase,events:[]});
  }
  tracking.sections.at(-1).events.push(event);
  if(marker==='stopped'){tracking.result='終了';tracking=null;}
 }
 return reconcileLifecycleGroups(groups,epochs);
}
// Older log responses may still contain the generic lifecycle category.
function logEntryCategory(entry){
 if(entry.category!=='イベント管理')return entry.category;
 const type=entry.message.match(/^\[(?:SERVO_)?EVENT\] phase=\w+ event_id=\d+ parent_id=\d+ type=(\d+)\b/)?.[1];
 return lifecycleNames[Number(type)]||'イベント（種類不明）';
}
function logGroupCategory(item){
 return item.kind==='theatre'?'小芝居':item.kind==='startup'?'起動':item.label||logEntryCategory(item.events[0]);
}
function logDetail(entry){
 const line=document.createElement('div'),time=document.createElement('time');line.className='log-line';
 const spoken=entry.message.match(/^\[SPEECH\] kind=\w+ phase=subtitle managed_id=\d+ text=(.*)$/);
 time.textContent=logTime(entry);line.append(time,spoken?'　発話文（受信）　'+spoken[1]:'　'+logEntryCategory(entry)+'　'+entry.message);
 return line;
}
function renderLogEntries(events,group){
 const signature=group+':'+JSON.stringify(events);
 if(signature===logPrevious)return;
 logPrevious=signature;
 const open=new Map([...logEntries.querySelectorAll('details[data-key]')].map(row=>[row.dataset.key,row.open]));
 const atTop=logScroll.scrollTop<=2;
 const anchor=atTop?null:[...logEntries.rows].find(row=>row.getBoundingClientRect().bottom>logScroll.getBoundingClientRect().top+24);
 const anchorTop=anchor?.getBoundingClientRect().top;
 const groups=group==='servo'?groupServoLogs(events):groupNormalLogs(events);
 const rows=document.createDocumentFragment();
 groups.sort((a,b)=>b.events[0].sequence-a.events[0].sequence);
 for(const item of groups){
  const first=item.events[0];
  const row=document.createElement('tr'),content=document.createElement('td');
  row.dataset.key=String(first.sequence);
  const category=logGroupCategory(item);
  for(const value of [logTime(first),category]){
   const cell=document.createElement('td');cell.textContent=value;row.append(cell);
  }
  if(item.label){
   const details=document.createElement('details'),summary=document.createElement('summary');
   details.dataset.key=row.dataset.key;details.open=open.get(details.dataset.key)??!item.result;
   const next=first.message.match(/phase=scheduled delay_minutes=(\d+)/)?.[1];
   const dream=item.kind==='sleep_talk'&&item.events.map(entry=>entry.message.match(/\bdream=([^ ]+)/)?.[1]).find(Boolean);
   const weatherText=item.kind==='weather_change'&&item.events.map(entry=>
    entry.message.match(/^\[WEATHER_CHANGE\] phase=requested (?:managed_id=\d+ )?transport=monologue text=(.*)$/)?.[1]).find(Boolean);
   const parentText=next?'次回は'+next+'分後':dream?'夢：'+dream:weatherText|| (first.category==='起動'?first.message:'');
   if(parentText){
    const parent=document.createElement('div');parent.className='log-parent';parent.textContent=parentText;content.append(parent);
   }
   summary.textContent=[next?'独り言':item.label,item.wakeReplyPlayed?'返事あり':'',item.turns?item.turns+'ターン':'',
    item.result||'進行中',(item.events.length+(item.cacheGroups||[]).reduce((n,g)=>n+g.events.length,0))+'件'].filter(Boolean).join(' ／ ');
   details.append(summary);
   if(item.sections){
    for(const section of item.sections){
     const heading=document.createElement('div');heading.className='log-phase';
     heading.textContent=trackingNames[section.phase]+'　'+logTime(section.events[0]);details.append(heading);
     for(const entry of section.events)details.append(logDetail(entry));
    }
   }else if(group==='events'){
    for(const cache of item.cacheGroups||[]){
     const preparation=document.createElement('details');
     const label=document.createElement('summary');
     label.textContent='音源準備 ／ '+(cache.result||'進行中');
     preparation.append(label);
     for(const entry of cache.events)preparation.append(logDetail(entry));
     details.append(preparation);
    }
    const diagnostics=[];
    for(const entry of item.events){
     if(normalLogDiagnostic(entry))diagnostics.push(entry);
     else details.append(logDetail(entry));
    }
    if(diagnostics.length){
     const debug=document.createElement('details'),heading=document.createElement('summary');
     heading.textContent='接続・音声の詳細（'+diagnostics.length+'件）';
     debug.append(heading);
     for(const entry of diagnostics)debug.append(logDetail(entry));
     details.append(debug);
    }
   }else for(const entry of item.events)details.append(logDetail(entry));
   content.append(details);
  }else content.textContent=first.message;
  row.append(content);rows.append(row);
 }
 logEntries.replaceChildren(rows);
 if(atTop)logScroll.scrollTop=0;
 else if(anchor){
  const next=[...logEntries.rows].find(row=>row.dataset.key===anchor.dataset.key);
  if(next)logScroll.scrollTop+=next.getBoundingClientRect().top-anchorTop;
 }
}
async function readLogs(){
 if(logPage.hidden||document.hidden||logReading||logDownloading)return;
 const group=logGroup,controller=new AbortController();
 logReading=controller;
 try{
  const response=await fetch('/api/stage1/logs?group='+group,{cache:'no-store',signal:controller.signal});
  if(!response.ok)throw Error('HTTP '+response.status);
  const data=await response.json();
  if(group!==logGroup||logPage.hidden)return;
  renderLogEntries(data.events,group);
  const sd={saved:'SD保存済み',waiting:'SD保存待ち',unavailable:'SDにアクセスできません'}[data.storage];
  logStorage.textContent=sd+(data.pending?'　未保存 '+data.pending+'件':'')+(data.dropped?'　取りこぼし '+data.dropped+'件':'');
  logStatus.textContent=data.events.length?'':'表示するログがありません。';
 }catch(e){if(e.name!=='AbortError')logStatus.textContent='ログを取得できません: '+e.message;}
 finally{if(logReading===controller)logReading=null;}
}
function stopLogRefresh(){if(logReading){logReading.abort();logReading=null;}}
for(const button of logGroups)button.addEventListener('click',()=>{
 logGroup=button.dataset.logGroup;
 for(const option of logGroups)option.setAttribute('aria-pressed',String(option===button));
 logPrevious='';logEntries.replaceChildren();logScroll.scrollTop=0;logStorage.textContent='';logStatus.textContent='読み込み中…';
 stopLogRefresh();readLogs();
});
document.getElementById('logRefresh').addEventListener('click',readLogs);
logDownload.addEventListener('click',async()=>{
 const group=logGroup;
 logDownloading=true;logDownload.disabled=true;stopLogRefresh();
 logStatus.textContent='SD履歴を取得中…';
 try{
  const response=await fetch('/api/stage1/logs?group='+group+'&download=1',{cache:'no-store'});
  if(!response.ok)throw Error(await response.text());
  const url=URL.createObjectURL(await response.blob()),link=document.createElement('a');
  link.href=url;link.download='stackchan-'+group+'.jsonl';link.click();
  setTimeout(()=>URL.revokeObjectURL(url),1000);
  logStatus.textContent='ダウンロードを開始しました。';
 }catch(e){logStatus.textContent=e.message;}
 finally{logDownloading=false;logDownload.disabled=false;}
});
window.addEventListener('hashchange',()=>{if(logPage.hidden)stopLogRefresh();else readLogs();});
document.addEventListener('visibilitychange',()=>{if(document.hidden)stopLogRefresh();else readLogs();});
setInterval(readLogs,5000);

const sensorGroups={"ltr":["ltr_enabled","als_gain","als_ms","proximity_threshold"],"camera":["camera_monitor","resolution","camera_override","target_y","auto_exposure","exposure_lines","global_gain","pre_limit","post_limit"],"log":["log_enabled","log_seconds"]};
const sensorKeys=Object.values(sensorGroups).flat(),sensorChecks=new Set(["ltr_enabled","camera_monitor","camera_override","auto_exposure","log_enabled"]);
const sensorEl=k=>document.getElementById('sensor_'+k);
const sensorPage=document.querySelector('[data-settings-page="sensors"]');
const sensorLogPage=document.querySelector('[data-settings-page="logs"]');
const sensorStatus=g=>document.getElementById('sensorStatus_'+g);
const sensorButtons=g=>[document.getElementById('sensorSave_'+g),document.getElementById('sensorReload_'+g)];
let sensorLoaded=false,sensorBusy=false,sensorLatest=null,sensorSaved=null,sensorPoll=null;
function sensorMonitoring(){return !!(sensorSaved&&(sensorSaved.ltr_enabled||sensorSaved.camera_monitor));}
function sensorSetBusy(busy){
 sensorBusy=busy;
 for(const group of Object.keys(sensorGroups))for(const button of sensorButtons(group))button.disabled=busy||!sensorLoaded;
 // Reload remains available after a failed first read.
 if(!busy&&!sensorLoaded)for(const group of Object.keys(sensorGroups))sensorButtons(group)[1].disabled=false;
}
function sensorValue(key){const el=sensorEl(key);return sensorChecks.has(key)?Number(el.checked):el.value===''?NaN:Number(el.value);}
function sensorDirty(group){return !sensorSaved||sensorGroups[group].some(key=>sensorValue(key)!==sensorSaved[key]);}
function sensorLoadGroup(group,settings){
 for(const key of sensorGroups[group]){const e=sensorEl(key);if(sensorChecks.has(key))e.checked=!!settings[key];else e.value=String(settings[key]);}
 if(group==='camera')sensorSyncInputs();
}
function sensorSyncInputs(){
 const override=sensorEl('camera_override').checked;
 for(const key of ['target_y','global_gain','pre_limit','post_limit'])
  sensorEl(key).disabled=!override;
 sensorEl('auto_exposure').disabled=false;
 sensorEl('exposure_lines').disabled=sensorEl('auto_exposure').checked;
}
sensorEl('camera_override').addEventListener('change',sensorSyncInputs);
sensorEl('auto_exposure').addEventListener('change',sensorSyncInputs);
function renderSensors(d,reloadGroup=null){
 const c=d.settings,v=d.snapshot;sensorLatest=v;sensorSaved=c;
 if(!sensorLoaded){
  for(const group of Object.keys(sensorGroups)){sensorLoadGroup(group,c);sensorStatus(group).textContent='読み込みました';}
  sensorLoaded=true;
 }else if(reloadGroup){
  sensorLoadGroup(reloadGroup,c);sensorStatus(reloadGroup).textContent='再読込しました（未保存の変更を破棄）';
 }
 const value=(x,unit='')=>Number.isFinite(x)&&x>=0?String(x)+unit:'—';
 const flag=x=>x===1?'ON':x===0?'OFF':'—';
 const result=x=>x===0?'OK':x===-11?'待ち':x===-16?'使用中':x===-61?'停止':x===-1?'未取得':'エラー '+x;
 const applied=v.revision===v.applied_revision&&v.apply_rc===0?'適用済み':v.apply_rc===0?'反映待ち':result(v.apply_rc);
 const wanted=c.resolution||v.resolution_default;
 const actual=v.resolution_width;
 const resolutionStatus=v.resolution_rc===0?(actual===wanted&&actual>0?'適用済み':'反映待ち'):
  v.resolution_rc===-11||v.resolution_rc===-16?'待機・カメラ空き待ち':'変更失敗 ('+v.resolution_rc+')';
 const resolutionText=actual===640?'640×480':actual===320?'320×240':'—';
 document.getElementById('sensorLive').textContent=[
  '測定: '+(!sensorMonitoring()?'停止':v.sampled_ms>0?((v.age_ms/1000).toFixed(1)+'秒前'):'未取得'),
  'LTR553: '+(c.ltr_enabled?result(v.ltr_rc)+'　CH0 / CH1: '+value(v.ch0)+' / '+value(v.ch1):'停止'),
  ...(c.ltr_enabled?['照度: '+(v.lux>=0?v.lux.toFixed(2)+' lx':'—')+'　測定ゲイン: '+value(v.als_gain,'倍')+' / '+value(v.als_ms,'ms')+'　近接: '+value(v.proximity)+'　飽和: '+flag(v.saturated)+'　近接判定: '+flag(v.near)]:[]),
  'GC0308: '+(c.camera_monitor?result(v.camera_rc)+'　'+resolutionText+(v.width===actual&&v.fps>0?' / '+v.fps+' fps':''):'監視停止　'+resolutionText),
  '解像度反映: '+resolutionStatus+'　送信上限: '+value(v.send_budget_ms,'ms')+'　鮮度: '+value(v.freshness_ms,'ms'),
  '対応: QVGA '+flag(v.qvga_supported)+' / VGA '+flag(v.vga_supported),
  ...(c.camera_monitor?[
   '平均 / 目標輝度: '+value(v.luma)+' / '+value(v.target)+'　AEC: '+flag(v.aec),
   '露出: '+value(v.exposure,' lines')+'　グローバルゲイン: '+value(v.gain),
   'プリ / ポストゲイン: '+value(v.pre_gain)+' / '+value(v.post_gain)+'　上限: '+value(v.pre_limit)+' / '+value(v.post_limit)
  ]:[]),
  '設定反映: '+applied,
  '直近人物検知: '+(sensorMonitoring()&&v.vision_ms>0?'frame '+v.frame+' / '+(v.vision_age_ms/1000).toFixed(1)+'秒前 / 有効 '+flag(v.vision_valid)+' / 顔 '+flag(v.face)+' / 人体 '+flag(v.body):'—')
 ].join('\n');
}
async function fetchSensors(reloadGroup=null){
 try{
  const r=await fetch('/api/stage1/sensors',{cache:'no-store'});
  if(!r.ok)throw Error('HTTP '+r.status);
  renderSensors(await r.json(),reloadGroup);
 }catch(e){
  if(reloadGroup)sensorStatus(reloadGroup).textContent='読込失敗: '+e.message;
  else if(!sensorLoaded)for(const group of Object.keys(sensorGroups))sensorStatus(group).textContent='読込失敗: '+e.message;
  else document.getElementById('sensorLive').textContent='監視値の読込失敗: '+e.message;
 }
}
async function readSensors(reloadGroup=null){
 if(sensorBusy)return;
 if(reloadGroup){
  // A user's action takes priority over polling. Wait for any in-flight GET
  // before issuing the explicit read so stale responses cannot overtake it.
  sensorSetBusy(true);
  try{if(sensorPoll)await sensorPoll;await fetchSensors(reloadGroup);}
  finally{sensorSetBusy(false);}
  return;
 }
 if(sensorPoll||document.hidden||(sensorPage.hidden&&(sensorLoaded||sensorLogPage.hidden))||(sensorLoaded&&!sensorMonitoring()))return;
 const first=!sensorLoaded;
 sensorPoll=fetchSensors();
 try{await sensorPoll;}
 finally{sensorPoll=null;if(first&&!sensorBusy)sensorSetBusy(false);}
}
document.getElementById('sensorUseCurrent').addEventListener('click',()=>{
 if(!sensorLoaded||!sensorSaved.camera_monitor||!sensorLatest||sensorLatest.camera_rc!==0){sensorStatus('camera').textContent='正常なカメラ測定値がありません';return;}
 const map={target_y:'target',auto_exposure:'aec',exposure_lines:'exposure',global_gain:'gain',pre_limit:'pre_limit',post_limit:'post_limit'};
 for(const [key,source] of Object.entries(map)){const e=sensorEl(key),v=sensorLatest[source];if(v<0)continue;if(sensorChecks.has(key))e.checked=!!v;else e.value=String(v);}
 sensorSyncInputs();sensorStatus('camera').textContent='入力欄へコピーしました（未保存）';
});
for(const [group,keys] of Object.entries(sensorGroups)){
 const form=document.getElementById('sensorSettings_'+group),status=sensorStatus(group);
 form.addEventListener('input',()=>{if(sensorLoaded)status.textContent=sensorDirty(group)?'未保存の変更があります':'保存済みの値と一致しています';});
 sensorButtons(group)[1].addEventListener('click',()=>readSensors(group));
 form.addEventListener('submit',async e=>{
  e.preventDefault();if(!sensorLoaded||sensorBusy)return;
  const body={group};
  for(const key of keys){const el=sensorEl(key),value=sensorValue(key);if(!Number.isInteger(value)||(!el.disabled&&!el.checkValidity())){status.textContent='入力値が不正です';return;}body[key]=value;}
  sensorSetBusy(true);
  try{
   if(sensorPoll)await sensorPoll;
   const r=await fetch('/api/stage1/sensors',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(body)});
   if(!r.ok)throw Error('HTTP '+r.status+' '+await r.text());
   const d=await r.json();renderSensors(d);
   const note=group==='camera'?'待機中に反映します（再起動不要）。':group==='ltr'?'次の測定処理から反映します。':'次のログ採取処理から反映します。';
   status.textContent='NVSへ保存しました。'+note+(sensorDirty(group)?' その後の入力変更は未保存です。':'');
  }catch(e){status.textContent='保存失敗: '+e.message;}
  finally{sensorSetBusy(false);}
 });
}
window.addEventListener('hashchange',()=>readSensors());
document.addEventListener('visibilitychange',()=>readSensors());
setInterval(readSensors,5000);
readSensors();

// Avoid concurrent large JSON responses on the memory-constrained server.
Promise.resolve().then(load).then(loadVoice).then(loadQuiet).then(loadEnvironment).then(wifiLoad).then(setupLoad).then(loadConversation).then(loadCharge).then(readLogs);
</script></body></html>)STAGE1PAGE";

void Reply(httpd_req_t* req, const char* status, const char* body) {
    httpd_resp_set_status(req, status);
    httpd_resp_set_type(req, "application/json; charset=utf-8");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    httpd_resp_sendstr(req, body);
}
esp_err_t Page(httpd_req_t* req) {
    httpd_resp_set_type(req, "text/html; charset=utf-8");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_send(req, PAGE, HTTPD_RESP_USE_STRLEN);
}
esp_err_t FaceMonitor(httpd_req_t* req) {
#if CONFIG_STACKCHAN_PERCEPTION_ENABLED
    const auto url = StackChanPerception::MonitorUrl();
    httpd_resp_set_status(req, "303 See Other");
    httpd_resp_set_hdr(req, "Location", url.c_str());
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_send(req, nullptr, 0);
#else
    return httpd_resp_send_err(req, HTTPD_404_NOT_FOUND, "Face tracking is disabled");
#endif
}
esp_err_t ReadPerception(httpd_req_t* req) {
#if CONFIG_STACKCHAN_PERCEPTION_ENABLED
    char json[160];
    const int quality=SettingsManager::PerceptionJpegQuality();
    std::snprintf(json, sizeof(json), "{\"fps\":%d,\"min_fps\":%d,\"max_fps\":%d,\"codec\":\"%s\",\"quality\":%d}",
                  SettingsManager::PerceptionFps(), perception_rate::kMinFps, perception_rate::kMaxFps,
                  "mjpeg",quality);
    Reply(req, "200 OK", json);
#else
    Reply(req, "404 Not Found", "{\"error\":\"face tracking disabled\"}");
#endif
    return ESP_OK;
}
esp_err_t ReadConfig(httpd_req_t* req) {
    Config c;
    {
        LvglLockGuard lock;
        c = GetConfig();
    }
    char json[384];
    std::snprintf(json, sizeof(json),
        "{\"wake_minute\":%u,\"sleep_minute\":%u,\"theatre\":%s,\"naps\":%s,\"nap_chance\":%u,"
        "\"theatre_min_seconds\":%u,\"theatre_max_seconds\":%u,"
        "\"nap_idle_min_minutes\":%u,\"nap_idle_max_minutes\":%u,"
        "\"nap_sleep_min_minutes\":%u,\"nap_sleep_max_minutes\":%u}",
        static_cast<unsigned>(c.wake_minute), static_cast<unsigned>(c.sleep_minute),
        c.theatre ? "true" : "false", c.naps ? "true" : "false",
        static_cast<unsigned>(c.nap_chance),
        static_cast<unsigned>(c.theatre_min_seconds), static_cast<unsigned>(c.theatre_max_seconds),
        static_cast<unsigned>(c.nap_idle_min_minutes), static_cast<unsigned>(c.nap_idle_max_minutes),
        static_cast<unsigned>(c.nap_sleep_min_minutes), static_cast<unsigned>(c.nap_sleep_max_minutes));
    Reply(req, "200 OK", json);
    return ESP_OK;
}
esp_err_t ReadQuiet(httpd_req_t* req) {
    const auto s = quiet_mode::GetStatus();
    const auto& v = s.settings;
    char json[512];
    std::snprintf(json, sizeof(json),
        "{\"active\":%s,\"clock_ready\":%s,\"until\":%u,\"now\":%u,\"remaining_seconds\":%u,"
        "\"settings\":{\"enabled\":%s,\"daily\":%s,\"start_time\":\"%02u:%02u\",\"end_time\":\"%02u:%02u\","
        "\"once_start\":%u,\"once_end\":%u,\"temporary_until\":%u,\"skip_until\":%u}}",
        s.active?"true":"false", s.clock_ready?"true":"false", (unsigned)s.until, (unsigned)s.now,
        (unsigned)(s.active?s.until-s.now:0), v.enabled?"true":"false", v.daily?"true":"false",
        (unsigned)(v.start_minute/60), (unsigned)(v.start_minute%60), (unsigned)(v.end_minute/60), (unsigned)(v.end_minute%60),
        (unsigned)v.once_start, (unsigned)v.once_end, (unsigned)v.temporary_until, (unsigned)v.skip_until);
    Reply(req, "200 OK", json);
    return ESP_OK;
}
bool JsonEscape(const char* source, char* output, size_t capacity) {
    if (!source || !output || capacity == 0) return false;
    size_t used = 0;
    for (const unsigned char* p = reinterpret_cast<const unsigned char*>(source); *p; ++p) {
        if (*p == '"' || *p == '\\') {
            if (used + 2 >= capacity) return false;
            output[used++] = '\\'; output[used++] = static_cast<char>(*p);
        } else if (*p < 0x20) {
            if (used + 6 >= capacity) return false;
            const int written = std::snprintf(output + used, capacity - used, "\\u%04x", *p);
            if (written != 6) return false;
            used += 6;
        } else {
            if (used + 1 >= capacity) return false;
            output[used++] = static_cast<char>(*p);
        }
    }
    output[used] = '\0';
    return true;
}
esp_err_t SendLog(httpd_req_t* req, const event_log::Snapshot& snapshot, bool download) {
    struct Scratch { char escaped[6 * 193 + 1]; char row[1400]; char chunk[4096]; };
    std::unique_ptr<Scratch, decltype(&heap_caps_free)> out(
        static_cast<Scratch*>(heap_caps_malloc(sizeof(Scratch), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT)),
        heap_caps_free);
    if (!out) return httpd_resp_send_500(req);
    size_t used = 0;
    for (unsigned i = 0; i < snapshot.count; ++i) {
        const auto& entry = snapshot.entries.get()[i];
        if (!JsonEscape(entry.message, out->escaped, sizeof(out->escaped))) return ESP_FAIL;
        const int length = std::snprintf(out->row, sizeof(out->row),
            "%s{\"sequence\":%llu,\"uptime_ms\":%llu,\"timestamp\":%lld,\"category\":\"%s\",\"message\":\"%s\"}%s",
            !download && i ? "," : "", static_cast<unsigned long long>(entry.sequence),
            static_cast<unsigned long long>(entry.uptime_ms), static_cast<long long>(entry.timestamp),
            event_log::CategoryName(entry), out->escaped, download ? "\n" : "");
        if (length < 0 || static_cast<size_t>(length) >= sizeof(out->row)) return ESP_FAIL;
        if (used + length > sizeof(out->chunk)) {
            if (httpd_resp_send_chunk(req, out->chunk, used) != ESP_OK) return ESP_FAIL;
            used = 0;
        }
        std::memcpy(out->chunk + used, out->row, length);
        used += length;
    }
    return used ? httpd_resp_send_chunk(req, out->chunk, used) : ESP_OK;
}

esp_err_t ReadLogs(httpd_req_t* req) {
    using namespace event_log;
    char query[80]{};
    char group_value[12]{};
    char download_value[4]{};
    const size_t length = httpd_req_get_url_query_len(req);
    if (length && (length >= sizeof(query) || httpd_req_get_url_query_str(req, query, sizeof(query)) != ESP_OK))
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid log query");
    const auto group_result = httpd_query_key_value(query, "group", group_value, sizeof(group_value));
    const bool servo = std::strcmp(group_value, "servo") == 0;
    if (group_result != ESP_ERR_NOT_FOUND &&
        (group_result != ESP_OK || (!servo && std::strcmp(group_value, "events") != 0)))
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid log group");
    const auto group = servo ? Group::Servo : Group::Events;
    const bool download = httpd_query_key_value(query, "download", download_value, sizeof(download_value)) == ESP_OK &&
                          std::strcmp(download_value, "1") == 0;
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    Snapshot snapshot;
    if (download) {
        if (!ReadArchive(group, snapshot)) {
            httpd_resp_set_type(req, "text/plain; charset=utf-8");
            httpd_resp_set_status(req, "503 Service Unavailable");
            return httpd_resp_sendstr(req, "SD履歴を取得できません。待機時にSDカードを確認して再試行してください。");
        }
        httpd_resp_set_type(req, "application/x-ndjson; charset=utf-8");
        httpd_resp_set_hdr(req, "Content-Disposition", servo ? "attachment; filename=stackchan-servo.jsonl" :
                           "attachment; filename=stackchan-events.jsonl");
    } else {
        snapshot = Recent(group);
        const auto status = GetStatus(group);
        const char* sd = status.storage == Storage::Saved ? "saved" :
                         status.storage == Storage::Unavailable ? "unavailable" : "waiting";
        char prefix[112];
        std::snprintf(prefix, sizeof(prefix), "{\"storage\":\"%s\",\"pending\":%u,\"dropped\":%u,\"events\":[",
                      sd, status.pending, status.dropped);
        httpd_resp_set_type(req, "application/json; charset=utf-8");
        if (httpd_resp_sendstr_chunk(req, prefix) != ESP_OK) return ESP_FAIL;
    }
    if (SendLog(req, snapshot, download) != ESP_OK) return ESP_FAIL;
    if (!download && httpd_resp_sendstr_chunk(req, "]}") != ESP_OK) return ESP_FAIL;
    return httpd_resp_send_chunk(req, nullptr, 0);
}


struct SensorField { const char* name; int32_t sensors::Settings::* member; const char* group; };
constexpr SensorField kSensorFields[] = {
    {"ltr_enabled", &sensors::Settings::ltr_enabled, "ltr"},
    {"als_gain", &sensors::Settings::als_gain, "ltr"},
    {"als_ms", &sensors::Settings::als_ms, "ltr"},
    {"proximity_threshold", &sensors::Settings::proximity_threshold, "ltr"},
    {"camera_monitor", &sensors::Settings::camera_monitor, "camera"},
    {"resolution", &sensors::Settings::resolution, "camera"},
    {"camera_override", &sensors::Settings::camera_override, "camera"},
    {"target_y", &sensors::Settings::target_y, "camera"},
    {"auto_exposure", &sensors::Settings::auto_exposure, "camera"},
    {"exposure_lines", &sensors::Settings::exposure_lines, "camera"},
    {"global_gain", &sensors::Settings::global_gain, "camera"},
    {"pre_limit", &sensors::Settings::pre_limit, "camera"},
    {"post_limit", &sensors::Settings::post_limit, "camera"},
    {"log_enabled", &sensors::Settings::log_enabled, "log"},
    {"log_seconds", &sensors::Settings::log_seconds, "log"},
};
esp_err_t ReadSensors(httpd_req_t* req) {
    const auto c=sensors::GetSettings();
    const auto v=sensors::Read();
    cJSON* root=cJSON_CreateObject();
    if(!root) return httpd_resp_send_500(req);
    cJSON* settings=cJSON_AddObjectToObject(root,"settings");
    cJSON* snapshot=cJSON_AddObjectToObject(root,"snapshot");
    bool ok=settings&&snapshot;
    for(const auto& field:kSensorFields) if(ok) ok=cJSON_AddNumberToObject(settings,field.name,c.*field.member)!=nullptr;
    const int64_t now=esp_timer_get_time()/1000;
    const struct {const char* key;double value;} fields[] = {
        {"sampled_ms",static_cast<double>(v.sampled_ms)},
        {"vision_ms",static_cast<double>(v.vision_ms)},
        {"vision_capture_ms",static_cast<double>(v.vision_capture_ms)},
        {"frame",static_cast<double>(v.frame)},
        {"ltr_rc",static_cast<double>(v.ltr_rc)},
        {"camera_rc",static_cast<double>(v.camera_rc)},
        {"apply_rc",static_cast<double>(v.apply_rc)},
        {"boot_rc",static_cast<double>(v.boot_rc)},
        {"als_gain",static_cast<double>(v.als_gain)},
        {"als_ms",static_cast<double>(v.als_ms)},
        {"als_status",static_cast<double>(v.als_status)},
        {"ch0",static_cast<double>(v.ch0)},
        {"ch1",static_cast<double>(v.ch1)},
        {"proximity",static_cast<double>(v.proximity)},
        {"saturated",static_cast<double>(v.saturated)},
        {"near",static_cast<double>(v.near)},
        {"lux",static_cast<double>(v.lux)},
        {"width",static_cast<double>(v.width)},
        {"height",static_cast<double>(v.height)},
        {"fps",static_cast<double>(v.fps)},
        {"format",static_cast<double>(v.format)},
        {"vga_supported",static_cast<double>(v.vga_supported)},
        {"qvga_supported",static_cast<double>(v.qvga_supported)},
        {"luma",static_cast<double>(v.luma)},
        {"target",static_cast<double>(v.target)},
        {"aec",static_cast<double>(v.aec)},
        {"exposure",static_cast<double>(v.exposure)},
        {"gain",static_cast<double>(v.gain)},
        {"pre_gain",static_cast<double>(v.pre_gain)},
        {"post_gain",static_cast<double>(v.post_gain)},
        {"pre_limit",static_cast<double>(v.pre_limit)},
        {"post_limit",static_cast<double>(v.post_limit)},
        {"face",static_cast<double>(v.face)},
        {"body",static_cast<double>(v.body)},
        {"vision_valid",static_cast<double>(v.vision_valid)},
        {"applied_revision",static_cast<double>(v.applied_revision)},
        {"revision",static_cast<double>(v.revision)},
        {"boot_resolution",static_cast<double>(v.boot_resolution)},
        {"resolution_width",static_cast<double>(v.resolution_width)},
        {"resolution_default",static_cast<double>(v.resolution_default)},
        {"resolution_rc",static_cast<double>(v.resolution_rc)},
        {"send_budget_ms",static_cast<double>(v.resolution_width>0 ? perception_transport::BudgetUs(v.resolution_width,v.resolution_width==640?480:240)/1000 : -1)},
        {"freshness_ms",v.resolution_width>0 ? static_cast<double>(perception_transport::AgeMs(v.resolution_width,v.resolution_width==640?480:240)) : -1.0},
        {"age_ms",static_cast<double>(v.sampled_ms?now-v.sampled_ms:0)},
        {"vision_age_ms",static_cast<double>(v.vision_ms?now-v.vision_ms:0)}
    };
    for(const auto& field:fields) if(ok) ok=cJSON_AddNumberToObject(snapshot,field.key,field.value)!=nullptr;
    char* body=ok?cJSON_PrintUnformatted(root):nullptr;
    cJSON_Delete(root);
    if(!body) return httpd_resp_send_500(req);
    Reply(req,"200 OK",body);
    cJSON_free(body);
    return ESP_OK;
}
esp_err_t WriteSensors(httpd_req_t* req) {
    if(!stackchan::web::HasJsonContentType(req)) {
        Reply(req,"415 Unsupported Media Type","{\"error\":\"JSON required\"}");return ESP_OK;
    }
    char body[513]{};
    if(req->content_len<1||req->content_len>=sizeof(body)){
        Reply(req,"400 Bad Request","{\"error\":\"invalid size\"}");return ESP_OK;
    }
    if(!stackchan::web::ReadBody(req,body,sizeof(body))){
        Reply(req,"408 Request Timeout","{\"error\":\"request body timeout\"}");return ESP_OK;
    }
    cJSON* root=cJSON_ParseWithLength(body,req->content_len);
    auto c=sensors::GetSettings();
    bool valid=cJSON_IsObject(root);
    const auto* group_item=valid?cJSON_GetObjectItemCaseSensitive(root,"group"):nullptr;
    // Keep the legacy complete-settings POST contract; a scoped POST only
    // merges its own fields into the latest server-side persisted settings.
    const char* group=cJSON_IsString(group_item)?group_item->valuestring:nullptr;
    if(group_item && (!group || (std::strcmp(group,"ltr") &&
       std::strcmp(group,"camera") && std::strcmp(group,"log")))) valid=false;
    bool camera_group=valid && (!group || !std::strcmp(group,"camera"));
    int expected_fields=group?1:0;
    for(const auto& field:kSensorFields){
        if(!valid) break;
        if(group && std::strcmp(group,field.group)) continue;
        ++expected_fields;
        const auto* value=cJSON_GetObjectItemCaseSensitive(root,field.name);
        if(!cJSON_IsNumber(value)||!std::isfinite(value->valuedouble)||value->valuedouble<0||
           value->valuedouble>4095||value->valuedouble!=value->valueint){valid=false;break;}
        c.*field.member=value->valueint;
    }
    // Reject mixed, unknown or duplicate keys in scoped requests.
    if(valid && group && cJSON_GetArraySize(root)!=expected_fields) valid=false;
    cJSON_Delete(root);
    if(!valid||!sensors::Valid(c)){
        Reply(req,"400 Bad Request","{\"error\":\"invalid sensor settings\"}");return ESP_OK;
    }
    // Prevent persisting a known unsupported format; unknown capability may
    // be validated on next boot (e.g. monitoring was disabled).
    const auto v=sensors::Read();
    if(camera_group && ((c.resolution==640&&v.vga_supported==0)||(c.resolution==320&&v.qvga_supported==0))){
        Reply(req,"400 Bad Request","{\"error\":\"format not compiled in\"}");return ESP_OK;
    }
    if(!sensors::Save(c)){
        Reply(req,"500 Internal Server Error","{\"error\":\"NVS save failed\"}");return ESP_OK;
    }
    return ReadSensors(req);
}

esp_err_t ReadEnvironment(httpd_req_t* req) {
    // Snapshot, escaped strings and the serialized response exceed half of the
    // 4 KiB HTTPD stack. Keep the complete scratch area in PSRAM so it cannot
    // overwrite httpd_req_t while formatting a response.
    struct Scratch {
        environment::Snapshot snapshot;
        environment::Settings settings;
        char region_override[256];
        char region_name[520];
        char city[256];
        char description[256];
        char json[2048];
    };
    Scratch* scratch = static_cast<Scratch*>(
        heap_caps_calloc(1, sizeof(Scratch), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    if (!scratch) {
        Reply(req, "503 Service Unavailable", "{\"error\":\"PSRAM unavailable\"}");
        return ESP_OK;
    }
    struct ReleaseScratch {
        Scratch* value;
        ~ReleaseScratch() {
            if (!value) return;
            // The saved API key must not remain in a freed PSRAM block.
            std::memset(value, 0, sizeof(*value));
            heap_caps_free(value);
        }
    } release{scratch};
    scratch->snapshot = environment::Read();
    scratch->settings = environment::GetSettings();
    const bool escaped = JsonEscape(scratch->settings.region_name, scratch->region_override,
                                    sizeof(scratch->region_override)) &&
        JsonEscape(scratch->snapshot.region_name, scratch->region_name,
                   sizeof(scratch->region_name)) &&
        JsonEscape(scratch->snapshot.city, scratch->city, sizeof(scratch->city)) &&
        JsonEscape(scratch->snapshot.description, scratch->description,
                   sizeof(scratch->description));
    std::memset(scratch->settings.weather_api_key, 0,
                sizeof(scratch->settings.weather_api_key));
    if (!escaped) {
        Reply(req, "500 Internal Server Error", "{\"error\":\"environment text too long\"}");
        return ESP_OK;
    }
    const int length = std::snprintf(scratch->json, sizeof(scratch->json),
        "{\"initialized\":%s,\"location_valid\":%s,\"weather_valid\":%s,"
        "\"weather_stale\":%s,\"weather_key_set\":%s,\"fetching\":%s,"
        "\"region_override\":\"%s\",\"region_name\":\"%s\",\"city\":\"%s\","
        "\"latitude\":%.6f,\"longitude\":%.6f,\"temperature_c\":%.2f,"
        "\"humidity_percent\":%u,\"condition_code\":%u,\"description\":\"%s\","
        "\"weather_age_minutes\":%llu,\"location_http\":%d,\"weather_http\":%d,"
        "\"sd_pending\":%s}",
        scratch->snapshot.initialized ? "true" : "false",
        scratch->snapshot.location_valid ? "true" : "false",
        scratch->snapshot.weather_valid ? "true" : "false",
        scratch->snapshot.weather_stale ? "true" : "false",
        scratch->snapshot.weather_key_set ? "true" : "false",
        scratch->snapshot.fetching ? "true" : "false",
        scratch->region_override, scratch->region_name, scratch->city,
        scratch->snapshot.latitude, scratch->snapshot.longitude,
        scratch->snapshot.temperature_c, scratch->snapshot.humidity_percent,
        scratch->snapshot.condition_code, scratch->description,
        static_cast<unsigned long long>(scratch->snapshot.weather_age_minutes),
        scratch->snapshot.location_http, scratch->snapshot.weather_http,
        stackchan_sd_nvs_backup_pending() ? "true" : "false");
    if (length < 0 || static_cast<size_t>(length) >= sizeof(scratch->json)) {
        Reply(req, "500 Internal Server Error", "{\"error\":\"environment response too large\"}");
        return ESP_OK;
    }
    Reply(req, "200 OK", scratch->json);
    return ESP_OK;
}
esp_err_t WriteEnvironment(httpd_req_t* req) {
    if (!stackchan::web::HasJsonContentType(req)) {
        Reply(req, "415 Unsupported Media Type", "{\"error\":\"JSON required\"}");
        return ESP_OK;
    }
    if (req->content_len < 1 || req->content_len > 512) {
        Reply(req, "413 Payload Too Large", "{\"error\":\"invalid size\"}");
        return ESP_OK;
    }
    char body[513]{};
    if (!stackchan::web::ReadBody(req, body, sizeof(body))) {
        Reply(req, "408 Request Timeout", "{\"error\":\"request body timeout\"}");
        return ESP_OK;
    }
    cJSON* root = cJSON_ParseWithLength(body, req->content_len);
    const cJSON* region = root ? cJSON_GetObjectItemCaseSensitive(root, "region_name") : nullptr;
    const cJSON* key = root ? cJSON_GetObjectItemCaseSensitive(root, "weather_api_key") : nullptr;
    const cJSON* clear = root ? cJSON_GetObjectItemCaseSensitive(root, "clear_key") : nullptr;
    auto settings = environment::GetSettings();
    const bool valid = cJSON_IsObject(root) && cJSON_IsString(region) &&
        cJSON_IsString(key) && (!clear || cJSON_IsBool(clear)) &&
        std::strlen(region->valuestring) < sizeof(settings.region_name) &&
        std::strlen(key->valuestring) < sizeof(settings.weather_api_key);
    if (valid) {
        std::snprintf(settings.region_name, sizeof(settings.region_name), "%s", region->valuestring);
        if (cJSON_IsTrue(clear)) settings.weather_api_key[0] = '\0';
        if (key->valuestring[0])
            std::snprintf(settings.weather_api_key, sizeof(settings.weather_api_key), "%s", key->valuestring);
    }
    const bool saved = valid && environment::SaveSettings(settings);
    std::memset(settings.weather_api_key, 0, sizeof(settings.weather_api_key));
    cJSON_Delete(root);
    Reply(req, !valid ? "400 Bad Request" : !saved ? "500 Internal Server Error" : "200 OK",
          !valid ? "{\"error\":\"invalid environment settings\"}" :
          !saved ? "{\"error\":\"NVS save failed\"}" :
          "{\"saved_nvs\":true,\"sd_backup_pending\":true}");
    return ESP_OK;
}
// Voice text settings are deliberately separate from the small 512-byte
// scheduler request. Temporary objects live in PSRAM to protect internal RAM.
bool Uint(const cJSON* root, const char* key, int min, int max, int step, int& value);
esp_err_t ReadVoice(httpd_req_t* req) {
    char query[40]{};
    if (httpd_req_get_url_query_len(req) &&
        httpd_req_get_url_query_str(req, query, sizeof(query)) == ESP_OK &&
        std::strcmp(query, "wake_reply_status=1") == 0) {
        char response[80]{};
        std::snprintf(response, sizeof(response), "{\"wake_reply_status\":\"%s\"}",
                      Application::GetInstance().WakeReplyStatus());
        Reply(req, "200 OK", response);
        return ESP_OK;
    }
    cJSON* json = cJSON_CreateObject();
    if (!json) { Reply(req, "503 Service Unavailable", "{\"error\":\"low memory\"}"); return ESP_OK; }
    {
        LvglLockGuard lock;
        const auto* c = voice::Current();
        if (c) {
            cJSON_AddStringToObject(json, "morning", c->morning);
            cJSON_AddStringToObject(json, "bedtime", c->bedtime);
            cJSON_AddStringToObject(json, "touch", c->touch);
            cJSON_AddStringToObject(json, "wake_word", c->wake_word);
            cJSON_AddStringToObject(json, "wake_reply", c->wake_reply);
            cJSON_AddStringToObject(json, "wake_reply_status", Application::GetInstance().WakeReplyStatus());
            cJSON_AddStringToObject(json, "timer", c->timer);
            cJSON_AddStringToObject(json, "snore", c->snore);
            cJSON_AddStringToObject(json, "sleep_talk_prompt", c->sleep_talk_prompt);
            cJSON_AddBoolToObject(json, "monologue_enabled", c->monologue_enabled);
            cJSON_AddStringToObject(json, "monologue_prompt", c->monologue_prompt);
            cJSON_AddNumberToObject(json, "snore_min", c->snore_min);
            cJSON_AddNumberToObject(json, "snore_max", c->snore_max);
            cJSON_AddNumberToObject(json, "talk_min", c->talk_min);
            cJSON_AddNumberToObject(json, "talk_max", c->talk_max);
            cJSON_AddNumberToObject(json, "monologue_min", c->monologue_min);
            cJSON_AddNumberToObject(json, "monologue_max", c->monologue_max);
            cJSON_AddNumberToObject(json, "mouth_percent", c->mouth_percent);
            cJSON_AddNumberToObject(json, "conversation_remark_percent", c->conversation_remark_percent);
        }
    }
    char* text = cJSON_PrintUnformatted(json);
    const bool filled = cJSON_GetObjectItemCaseSensitive(json, "morning") != nullptr;
    cJSON_Delete(json);
    if (!filled || !text) {
        if (text) cJSON_free(text);
        Reply(req, "503 Service Unavailable", "{\"error\":\"voice settings unavailable\"}");
        return ESP_OK;
    }
    Reply(req, "200 OK", text);
    cJSON_free(text);
    return ESP_OK;
}
bool VoiceText(const cJSON* json, const char* name, char* dest, size_t capacity) {
    const auto* item = cJSON_GetObjectItemCaseSensitive(json, name);
    if (!cJSON_IsString(item) || !item->valuestring) return false;
    const size_t len = std::strlen(item->valuestring);
    if (len >= capacity) return false;
    std::memcpy(dest, item->valuestring, len + 1);
    return true;
}
esp_err_t WriteVoice(httpd_req_t* req) {
    if (!stackchan::web::HasJsonContentType(req)) {
        Reply(req,"415 Unsupported Media Type","{\"error\":\"JSON required\"}"); return ESP_OK;
    }
    if (req->content_len <= 0 || req->content_len > 8192) {
        Reply(req,"413 Payload Too Large","{\"error\":\"invalid size\"}"); return ESP_OK;
    }
    char* buf = static_cast<char*>(heap_caps_malloc(req->content_len + 1, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    void* memory = heap_caps_malloc(sizeof(voice::Settings), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!buf || !memory) {
        if (buf) heap_caps_free(buf);
        if (memory) heap_caps_free(memory);
        Reply(req,"503 Service Unavailable","{\"error\":\"PSRAM unavailable\"}"); return ESP_OK;
    }
    auto* draft = new(memory) voice::Settings();
    if (!stackchan::web::ReadBody(req, buf, req->content_len + 1)) {
        heap_caps_free(memory); heap_caps_free(buf);
        Reply(req,"408 Request Timeout","{\"error\":\"request body timeout\"}"); return ESP_OK;
    }
    cJSON* root = cJSON_Parse(buf);
    heap_caps_free(buf);
    // Slider-only save reuses this endpoint and the existing SD mirror.
    if (cJSON_IsObject(root) && root->child && !root->child->next &&
        root->child->string && std::strcmp(root->child->string,"mouth_percent")==0) {
        int size=0;
        const bool valid=Uint(root,"mouth_percent",30,100,1,size);
        bool saved=false;
        if(valid) {
            LvglLockGuard lock;
            saved=voice::SaveMouthPercent(static_cast<uint8_t>(size));
        }
        cJSON_Delete(root);
        heap_caps_free(memory);
        Reply(req,!valid?"400 Bad Request":!saved?"500 Internal Server Error":"200 OK",
              !valid?"{\"error\":\"invalid mouth size\"}":
              !saved?"{\"error\":\"NVS save failed\"}":"{\"ok\":true}");
        return ESP_OK;
    }
    const auto* c = root;
    int snore_lo=0, snore_hi=0, talk_lo=0, talk_hi=0, monologue_lo=0, monologue_hi=0;
    int mouth_percent=100, remark_percent=5;
    const auto* remark_size=cJSON_GetObjectItemCaseSensitive(c,"conversation_remark_percent");
    const auto* mouth_size=cJSON_GetObjectItemCaseSensitive(c,"mouth_percent");
    const auto* wake_reply=cJSON_GetObjectItemCaseSensitive(c,"wake_reply");
    const auto* monologue_enabled = cJSON_IsObject(c) ?
        cJSON_GetObjectItemCaseSensitive(c, "monologue_enabled") : nullptr;
    const bool valid = cJSON_IsObject(c) &&
        VoiceText(c,"morning",draft->morning,sizeof(draft->morning)) &&
        VoiceText(c,"bedtime",draft->bedtime,sizeof(draft->bedtime)) &&
        VoiceText(c,"touch",draft->touch,sizeof(draft->touch)) &&
        VoiceText(c,"wake_word",draft->wake_word,sizeof(draft->wake_word)) &&
        (!wake_reply || VoiceText(c,"wake_reply",draft->wake_reply,sizeof(draft->wake_reply))) &&
        VoiceText(c,"timer",draft->timer,sizeof(draft->timer)) &&
        VoiceText(c,"snore",draft->snore,sizeof(draft->snore)) &&
        VoiceText(c,"sleep_talk_prompt",draft->sleep_talk_prompt,sizeof(draft->sleep_talk_prompt)) &&
        cJSON_IsBool(monologue_enabled) &&
        VoiceText(c,"monologue_prompt",draft->monologue_prompt,sizeof(draft->monologue_prompt)) &&
        Uint(c,"snore_min",1,3600,1,snore_lo) && Uint(c,"snore_max",1,3600,1,snore_hi) &&
        Uint(c,"talk_min",1,3600,1,talk_lo) && Uint(c,"talk_max",1,3600,1,talk_hi) &&
        Uint(c,"monologue_min",1,1440,1,monologue_lo) &&
        Uint(c,"monologue_max",1,1440,1,monologue_hi) &&
        (!mouth_size || Uint(c,"mouth_percent",30,100,1,mouth_percent)) &&
        (!remark_size || Uint(c,"conversation_remark_percent",0,100,1,remark_percent));
    draft->snore_min=snore_lo; draft->snore_max=snore_hi;
    draft->talk_min=talk_lo; draft->talk_max=talk_hi;
    draft->monologue_enabled=cJSON_IsTrue(monologue_enabled);
    draft->monologue_min=monologue_lo; draft->monologue_max=monologue_hi;
    bool saved=false;
    if (valid) {
        LvglLockGuard lock;
        // Older Web clients omit the field; keep the current saved size.
        if (!mouth_size && voice::Current()) mouth_percent=voice::Current()->mouth_percent;
        if (!wake_reply && voice::Current())
            std::memcpy(draft->wake_reply, voice::Current()->wake_reply, sizeof(draft->wake_reply));
        if (!remark_size && voice::Current()) remark_percent=voice::Current()->conversation_remark_percent;
        draft->conversation_remark_percent=static_cast<uint8_t>(remark_percent);
        draft->mouth_percent=static_cast<uint8_t>(mouth_percent);
        if (voice::Valid(*draft)) saved=voice::Save(*draft, wake_reply != nullptr);
    }
    cJSON_Delete(root);
    heap_caps_free(memory);
    char response[96]{};
    std::snprintf(response, sizeof(response), "{\"ok\":true,\"wake_reply_status\":\"%s\"}",
                  Application::GetInstance().WakeReplyStatus());
    Reply(req, !valid?"400 Bad Request":!saved?"500 Internal Server Error":"200 OK",
        !valid?"{\"error\":\"invalid voice settings\"}":
        !saved?"{\"error\":\"NVS save failed\"}":response);
    return ESP_OK;
}
bool Uint(const cJSON* root, const char* key, int min, int max, int step, int& value) {
    const cJSON* item = cJSON_GetObjectItemCaseSensitive(root, key);
    if (!cJSON_IsNumber(item)) return false;
    const double n = item->valuedouble;
    if (n < min || n > max || n != static_cast<int>(n) || static_cast<int>(n) % step) return false;
    value = static_cast<int>(n);
    return true;
}
bool QuietTime(const cJSON* root, const char* key, uint16_t& minute) {
    const auto* item = cJSON_GetObjectItemCaseSensitive(root, key);
    if (!cJSON_IsString(item) || std::strlen(item->valuestring)!=5) return false;
    const char* s = item->valuestring;
    if(s[2]!=':'||s[0]<'0'||s[0]>'9'||s[1]<'0'||s[1]>'9'||s[3]<'0'||s[3]>'9'||s[4]<'0'||s[4]>'9') return false;
    const unsigned h=(s[0]-'0')*10+s[1]-'0', m=(s[3]-'0')*10+s[4]-'0';
    if(h>=24||m>=60)return false;
    minute=h*60+m;return true;
}
esp_err_t WriteQuiet(httpd_req_t* req) {
    if (!stackchan::web::HasJsonContentType(req)) {
        Reply(req,"415 Unsupported Media Type","{\"error\":\"JSON required\"}");return ESP_OK;
    }
    if(req->content_len<1||req->content_len>256){
        Reply(req,"400 Bad Request","{\"error\":\"invalid quiet request\"}");return ESP_OK;
    }
    char body[257]{};
    if (!stackchan::web::ReadBody(req, body, sizeof(body))) return ESP_FAIL;
    cJSON* root=cJSON_ParseWithLength(body,req->content_len);
    using namespace quiet_mode;
    Request request;
    bool valid=cJSON_IsObject(root);
    const auto* action=cJSON_GetObjectItemCaseSensitive(root,"action");
    if(valid){
        const char* name=cJSON_IsString(action)?action->valuestring:"";
        if(!action||!std::strcmp(name,"minutes")){
            int n=0;valid=Uint(root,"minutes",action?1:0,1440,1,n);
            request.action=n?Action::Minutes:Action::Cancel;request.minutes=n;
        } else if(!std::strcmp(name,"cancel"))request.action=Action::Cancel;
        else if(!std::strcmp(name,"until")){
            request.action=Action::Until;valid=QuietTime(root,"end_time",request.end);
        } else if(!std::strcmp(name,"schedule")){
            request.action=Action::Schedule;
            const auto* enabled=cJSON_GetObjectItemCaseSensitive(root,"enabled");
            const auto* daily=cJSON_GetObjectItemCaseSensitive(root,"daily");
            valid=cJSON_IsBool(enabled)&&cJSON_IsBool(daily)&&QuietTime(root,"start_time",request.start)&&
                QuietTime(root,"end_time",request.end)&&request.start!=request.end;
            request.enabled=cJSON_IsTrue(enabled);request.daily=cJSON_IsTrue(daily);
        } else valid=false;
    }
    cJSON_Delete(root);
    const auto result=valid?Apply(request):ESP_ERR_INVALID_ARG;
    if(result==ESP_OK)return ReadQuiet(req);
    Reply(req,(result==ESP_ERR_INVALID_ARG||result==ESP_ERR_INVALID_STATE)?"400 Bad Request":"500 Internal Server Error",
        result==ESP_ERR_INVALID_STATE?"{\"error\":\"clock unavailable\"}":result==ESP_ERR_INVALID_ARG?"{\"error\":\"invalid quiet settings\"}":"{\"error\":\"NVS save failed\"}");
    return ESP_OK;
}
esp_err_t ReadDetectionTest(httpd_req_t* req) {
#if CONFIG_STACKCHAN_PERCEPTION_ENABLED
    DetectionTestConfig c;
    bool available;
    unsigned state;
    uint32_t owner;
    {
        LvglLockGuard lock;
        available=CanStartDetectionTest();
        state=static_cast<unsigned>(GetDetectionTestState());
        owner=DetectionTestOwner();
        c=GetDetectionTestConfig();
    }
    char json[384];
    std::snprintf(json,sizeof(json),
        "{\"available\":%s,\"state\":%u,\"owner\":%lu,\"config\":{\"mask\":%d,"
        "\"body_threshold\":%d,\"body_follow\":%d,\"face_threshold\":%d,\"face_follow\":%d,"
        "\"nms\":%d,\"min_face\":%d,\"contact\":%d,\"away\":%d,\"revision\":%lu}}",
        available?"true":"false",state,static_cast<unsigned long>(owner),c.mask,
        c.body_threshold,c.body_follow,c.face_threshold,c.face_follow,c.nms,c.min_face,c.contact,c.away,
        static_cast<unsigned long>(c.revision));
    Reply(req,"200 OK",json);
#else
    Reply(req,"404 Not Found","{\"error\":\"face tracking disabled\"}");
#endif
    return ESP_OK;
}
esp_err_t WriteDetectionTest(httpd_req_t* req) {
#if CONFIG_STACKCHAN_PERCEPTION_ENABLED
    if (!stackchan::web::HasJsonContentType(req)) {
        Reply(req,"415 Unsupported Media Type","{\"error\":\"JSON required\"}");
        return ESP_OK;
    }
    char body[384]{};
    if (req->content_len<1 || req->content_len>=sizeof(body)) {
        Reply(req,"400 Bad Request","{\"error\":\"invalid size\"}"); return ESP_OK;
    }
    if (!stackchan::web::ReadBody(req,body,sizeof(body))) {
        Reply(req,"408 Request Timeout","{\"error\":\"request body timeout\"}"); return ESP_OK;
    }
    cJSON* root=cJSON_ParseWithOpts(body,nullptr,1);
    int client=0;
    const char* action=cJSON_GetStringValue(cJSON_GetObjectItemCaseSensitive(root,"action"));
    bool valid=cJSON_IsObject(root) && action && Uint(root,"client",1,2147483647,1,client);
    bool accepted=false;
    const bool normal_read=valid && std::strcmp(action,"load_normal")==0;
    const bool normal_write=valid && std::strcmp(action,"save_normal")==0;
    DetectionTestConfig c;
    if (valid && (normal_write || std::strcmp(action,"start")==0 || std::strcmp(action,"apply")==0)) {
        const auto read=[&](const char* key,int lo,int hi,uint8_t& out) {
            int n=0;
            if (!Uint(root,key,lo,hi,1,n)) return false;
            out=static_cast<uint8_t>(n);
            return true;
        };
        valid=read("mask",1,7,c.mask) &&
            read("body_threshold",1,100,c.body_threshold) && read("body_follow",1,100,c.body_follow) &&
            read("face_threshold",1,100,c.face_threshold) && read("face_follow",1,100,c.face_follow) &&
            read("nms",1,100,c.nms) && read("min_face",16,120,c.min_face) &&
            read("contact",1,60,c.contact) && read("away",1,90,c.away) && c.Valid();
    }
    if(valid && (normal_read || normal_write)) {
        bool allowed=normal_read;
        if(normal_write) {
            LvglLockGuard lock;
            allowed=!DetectionTestBusy() || (DetectionTestActive() && DetectionTestOwner()==static_cast<uint32_t>(client));
            if(allowed && DetectionTestActive()) RefreshDetectionTest(client);
        }
        cJSON_Delete(root);
        if(!allowed) { Reply(req,"409 Conflict","{\"error\":\"test owned by another client\"}"); return ESP_OK; }
        char json[256]{};
        if(normal_write) std::snprintf(json,sizeof(json),
            "{\"body_threshold\":%d,\"body_follow\":%d,\"face_threshold\":%d,\"face_follow\":%d,"
            "\"nms\":%d,\"min_face\":%d,\"contact\":%d,\"away\":%d}",
            c.body_threshold,c.body_follow,c.face_threshold,c.face_follow,c.nms,c.min_face,c.contact,c.away);
        // Server I/O never holds LVGL or the motion/resource locks.
        std::string response;
        if(!StackChanPerception::NormalVisionConfig(json,response)) {
            Reply(req,"502 Bad Gateway","{\"error\":\"server config request failed; reload to verify\"}"); return ESP_OK;
        }
        cJSON* returned=cJSON_Parse(response.c_str());
        const cJSON* vision=cJSON_GetObjectItemCaseSensitive(returned,"vision");
        DetectionTestConfig received;
        const auto get=[&](const char* key,int lo,int hi,uint8_t& out) {
            int value=0;
            if(!Uint(vision,key,lo,hi,1,value)) return false;
            out=static_cast<uint8_t>(value);
            return true;
        };
        const bool ok=cJSON_IsObject(vision) &&
            get("body_threshold",1,100,received.body_threshold) && get("body_follow",1,100,received.body_follow) &&
            get("face_threshold",1,100,received.face_threshold) && get("face_follow",1,100,received.face_follow) &&
            get("nms",1,100,received.nms) && get("min_face",16,120,received.min_face) &&
            get("contact",1,60,received.contact) && get("away",1,90,received.away) && received.Valid();
        received.mask=c.mask;
        cJSON_Delete(returned);
        if(!ok || (normal_write && received.Values()!=c.Values())) {
            Reply(req,"502 Bad Gateway","{\"error\":\"server config not verified\"}"); return ESP_OK;
        }
        Reply(req,"200 OK",response.c_str());
        return ESP_OK;
    }
    if (valid) {
        LvglLockGuard lock;
        if (std::strcmp(action,"stop")==0) accepted=StopDetectionTest(client);
        else if (std::strcmp(action,"heartbeat")==0) accepted=RefreshDetectionTest(client);
        else if (std::strcmp(action,"start")==0) accepted=StartDetectionTest(client,c);
        else if (std::strcmp(action,"apply")==0)
            accepted=DetectionTestBusy()?UpdateDetectionTest(client,c):SaveDetectionTestDraft(c);
        else valid=false;
    }
    cJSON_Delete(root);
    if (!valid) Reply(req,"400 Bad Request","{\"error\":\"invalid detection test request\"}");
    else if (!accepted) Reply(req,"409 Conflict","{\"error\":\"test unavailable or not owned\"}");
    else return ReadDetectionTest(req);
    return ESP_OK;
#else
    return ReadDetectionTest(req);
#endif
}
esp_err_t WritePerception(httpd_req_t* req) {
#if CONFIG_STACKCHAN_PERCEPTION_ENABLED
    if (!stackchan::web::HasJsonContentType(req)) {
        Reply(req, "415 Unsupported Media Type", "{\"error\":\"JSON required\"}");
        return ESP_OK;
    }
    char buf[65]{};
    if (req->content_len < 1 || req->content_len >= sizeof(buf)) {
        Reply(req, "400 Bad Request", "{\"error\":\"invalid size\"}");
        return ESP_OK;
    }
    if (!stackchan::web::ReadBody(req, buf, sizeof(buf))) {
        Reply(req, "408 Request Timeout", "{\"error\":\"request body timeout\"}");
        return ESP_OK;
    }
    cJSON* root = cJSON_ParseWithOpts(buf, nullptr, 1);
    int fps=0, quality=0;
    const auto* codec=cJSON_GetObjectItemCaseSensitive(root,"codec");
    const bool video_request=cJSON_GetObjectItemCaseSensitive(root,"quality")!=nullptr;
    const bool valid=cJSON_IsObject(root) && (video_request?
        !cJSON_GetObjectItemCaseSensitive(root,"fps") &&
        (!codec || (cJSON_IsString(codec) && codec->valuestring &&
        std::strcmp(codec->valuestring,"mjpeg")==0)) &&
        Uint(root,"quality",1,100,1,quality):
        !codec &&
        !cJSON_GetObjectItemCaseSensitive(root,"quality") &&
        Uint(root,"fps",perception_rate::kMinFps,perception_rate::kMaxFps,1,fps));
    cJSON_Delete(root);
    if (!valid) {
        Reply(req, "400 Bad Request", "{\"error\":\"invalid tracking settings\"}");
        return ESP_OK;
    }
    if (!(video_request?SettingsManager::SavePerceptionJpegQuality(quality):SettingsManager::SavePerceptionFps(fps))) {
        Reply(req, "500 Internal Server Error", "{\"error\":\"NVS save failed\"}");
        return ESP_OK;
    }
    return ReadPerception(req);
#else
    return ReadPerception(req);
#endif
}
esp_err_t WriteConfig(httpd_req_t* req) {
    if (!stackchan::web::HasJsonContentType(req)) {
        Reply(req, "415 Unsupported Media Type", "{\"error\":\"JSON required\"}");
        return ESP_OK;
    }
    if (req->content_len <= 0 || req->content_len > 512) {
        Reply(req, "413 Payload Too Large", "{\"error\":\"invalid size\"}");
        return ESP_OK;
    }
    char buf[513]{};
    if (!stackchan::web::ReadBody(req, buf, sizeof(buf))) {
        Reply(req,"408 Request Timeout","{\"error\":\"request body timeout\"}"); return ESP_OK;
    }
    cJSON* root = cJSON_Parse(buf);
    int wake = 0, sleep = 0, chance = 0;
    int theatre_min = 0, theatre_max = 0, nap_idle_min = 0, nap_idle_max = 0;
    int nap_sleep_min = 0, nap_sleep_max = 0;
    const cJSON* theatre = root ? cJSON_GetObjectItemCaseSensitive(root, "theatre") : nullptr;
    const cJSON* naps = root ? cJSON_GetObjectItemCaseSensitive(root, "naps") : nullptr;
    const bool valid = root && cJSON_IsObject(root) &&
        Uint(root, "wake_minute", 0, 1439, 1, wake) &&
        Uint(root, "sleep_minute", 0, 1439, 1, sleep) &&
        Uint(root, "nap_chance", 0, 100, 5, chance) &&
        Uint(root, "theatre_min_seconds", 10, 3600, 10, theatre_min) &&
        Uint(root, "theatre_max_seconds", 10, 3600, 10, theatre_max) &&
        Uint(root, "nap_idle_min_minutes", 1, 1440, 1, nap_idle_min) &&
        Uint(root, "nap_idle_max_minutes", 1, 1440, 1, nap_idle_max) &&
        Uint(root, "nap_sleep_min_minutes", 1, 1440, 1, nap_sleep_min) &&
        Uint(root, "nap_sleep_max_minutes", 1, 1440, 1, nap_sleep_max) &&
        cJSON_IsBool(theatre) && cJSON_IsBool(naps) && wake != sleep &&
        theatre_min <= theatre_max && nap_idle_min <= nap_idle_max &&
        nap_sleep_min <= nap_sleep_max;
    if (valid) {
        Config c{};
        c.wake_minute = wake;
        c.sleep_minute = sleep;
        c.theatre = cJSON_IsTrue(theatre);
        c.naps = cJSON_IsTrue(naps);
        c.nap_chance = chance;
        c.theatre_min_seconds = theatre_min;
        c.theatre_max_seconds = theatre_max;
        c.nap_idle_min_minutes = nap_idle_min;
        c.nap_idle_max_minutes = nap_idle_max;
        c.nap_sleep_min_minutes = nap_sleep_min;
        c.nap_sleep_max_minutes = nap_sleep_max;
        bool saved;
        {
            LvglLockGuard lock;
            saved = SetConfig(c);
        }
        Reply(req, saved ? "200 OK" : "500 Internal Server Error",
              saved ? "{\"ok\":true}" : "{\"error\":\"NVS save failed\"}");
    } else Reply(req, "400 Bad Request", "{\"error\":\"invalid configuration\"}");
    cJSON_Delete(root);
    return ESP_OK;
}
}

esp_err_t TriggerAction(httpd_req_t* req) {
    if (!stackchan::web::HasJsonContentType(req)) {
        Reply(req, "415 Unsupported Media Type", "{\"error\":\"JSON required\"}");
        return ESP_OK;
    }
    if (req->content_len < 1 || req->content_len > 96) {
        Reply(req, "400 Bad Request", "{\"error\":\"invalid action request\"}");
        return ESP_OK;
    }
    char body[97]{};
    if (!stackchan::web::ReadBody(req, body, sizeof(body))) {
        Reply(req,"408 Request Timeout","{\"error\":\"request body timeout\"}"); return ESP_OK;
    }
    cJSON* request = cJSON_Parse(body);
    const cJSON* action = request ? cJSON_GetObjectItemCaseSensitive(request, "action") : nullptr;
    bool accepted = false;
    if (cJSON_IsString(action) && action->valuestring && std::strlen(action->valuestring) <= 32) {
        const char* name = action->valuestring;
        if (std::strncmp(name, "rgb:", 4) == 0) {
            const auto* color = stackchan::rgb_test::Find(name + 4);
            const bool random = std::strcmp(name + 4, "Random") == 0;
            if (color || random) {
                // Same admission for starting and automatically resuming the test.
                LvglLockGuard lock;
                accepted = RequestRgbTest(name + 4);
                if (accepted) ESP_LOGI(TAG, "RGB test: %s", name + 4);
            }
        } else {
            accepted = RequestCue(name);
        }
    }
    cJSON_Delete(request);
    Reply(req, accepted ? "202 Accepted" : "409 Conflict",
          accepted ? "{\"queued\":true}" : "{\"error\":\"unknown action or busy\"}");
    return ESP_OK;
}

esp_err_t TriggerVoiceTest(httpd_req_t* req) {
    if (!stackchan::web::HasJsonContentType(req)) {
        Reply(req, "415 Unsupported Media Type", "{\"error\":\"JSON required\"}");
        return ESP_OK;
    }
    if (req->content_len < 1 || req->content_len > 2048) {
        Reply(req, "413 Payload Too Large", "{\"error\":\"invalid test size\"}");
        return ESP_OK;
    }
    char* body = static_cast<char*>(heap_caps_malloc(
        req->content_len + 1, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    if (!body) {
        Reply(req, "503 Service Unavailable", "{\"error\":\"PSRAM unavailable\"}");
        return ESP_OK;
    }
    if (!stackchan::web::ReadBody(req, body, req->content_len + 1)) {
        heap_caps_free(body);
        Reply(req,"408 Request Timeout","{\"error\":\"request body timeout\"}"); return ESP_OK;
    }
    const int received = req->content_len;
    body[received] = '\0';
    cJSON* root = cJSON_ParseWithLength(body, received);
    const cJSON* item = root ? cJSON_GetObjectItemCaseSensitive(root, "text") : nullptr;
    const cJSON* kind_item = root ? cJSON_GetObjectItemCaseSensitive(root, "kind") : nullptr;
    const char* content = cJSON_IsString(item) ? item->valuestring : nullptr;
    const char* kind = cJSON_IsString(kind_item) ? kind_item->valuestring : "test";
    const size_t len = content ? std::strlen(content) : 0;
    const bool valid_kind = std::strcmp(kind,"test")==0 || std::strcmp(kind,"monologue")==0;
    const bool valid = valid_kind && content && len >= 1 && len <= 512;
    bool accepted = false;
    if (valid) {
        LvglLockGuard lock;
        accepted = RequestVoiceTest(kind, content);
    }
    cJSON_Delete(root);
    heap_caps_free(body);
    Reply(req, !valid ? "400 Bad Request" :
          accepted ? "202 Accepted" : "409 Conflict",
          !valid ? "{\"error\":\"text must be 1 to 512 bytes\"}" :
          accepted ? "{\"queued\":true}" :
          "{\"error\":\"speech busy or unavailable\"}");
    return ESP_OK;
}

// All POST endpoints share the same HTTPD task. Measure their worst-case stack
// use without changing the established NVS save, SD backup or response paths.
#if CONFIG_WAKE_WORD_SWITCHING
esp_err_t SendWakeModel(httpd_req_t* req) {
    const auto status = wake_model::GetStatus();
    cJSON* json = cJSON_CreateObject();
    if (!json) { Reply(req, "503 Service Unavailable", "{\"error\":\"low memory\"}"); return ESP_OK; }
    cJSON_AddStringToObject(json, "selected", status.selected);
    cJSON_AddStringToObject(json, "active", status.active);
    cJSON_AddBoolToObject(json, "micro_registered", status.micro_registered);
    cJSON_AddStringToObject(json, "micro_name", status.micro_name);
    cJSON_AddNumberToObject(json, "micro_size", status.micro_size);
    cJSON_AddNumberToObject(json, "micro_generation", status.micro_generation);
    cJSON_AddBoolToObject(json, "boot_blocked", status.boot_blocked);
    cJSON_AddBoolToObject(json, "reboot_required", status.reboot_required);
    cJSON_AddNumberToObject(json, "score", status.metrics.score);
    cJSON_AddNumberToObject(json, "average", status.metrics.average);
    cJSON_AddNumberToObject(json, "peak", status.metrics.peak);
    cJSON_AddNumberToObject(json, "arena_used", status.metrics.arena_used);
    cJSON_AddNumberToObject(json, "arena_capacity", status.metrics.arena_capacity);
    cJSON_AddNumberToObject(json, "invoke_us", status.metrics.invoke_us);
    cJSON_AddNumberToObject(json, "max_invoke_us", status.metrics.max_invoke_us);
    const auto& m = status.metrics;
    const int64_t now = esp_timer_get_time();
    const auto add_age = [&](const char* key, int64_t when) {
        if (when < 0) cJSON_AddNullToObject(json, key);
        else cJSON_AddNumberToObject(json, key, static_cast<double>(now - when) / 1000.0);
    };
    const auto add_dbfs = [&](const char* key, float mean_square) {
        if (!m.input_samples) cJSON_AddNullToObject(json, key);
        else cJSON_AddNumberToObject(json, key,
            mean_square > 1.0e-12f ? 10.0 * std::log10(mean_square) : -120.0);
    };
    cJSON_AddNumberToObject(json, "frames", m.frames);
    cJSON_AddNumberToObject(json, "warmup_remaining", m.warmup_remaining);
    cJSON_AddNumberToObject(json, "average_peak", m.average_peak);
    cJSON_AddNumberToObject(json, "armed_average_peak", m.armed_average_peak);
    cJSON_AddNumberToObject(json, "detections", m.detections);
    cJSON_AddNumberToObject(json, "resets", m.resets);
    cJSON_AddNumberToObject(json, "input_samples", m.input_samples);
    cJSON_AddNumberToObject(json, "init_stack_free", m.init_stack_free);
    cJSON_AddBoolToObject(json, "capture_available", m.capture_available);
    cJSON_AddNumberToObject(json, "captured_samples", m.captured_samples);
    if (m.last_feed_us < 0) cJSON_AddNullToObject(json, "threshold");
    else cJSON_AddNumberToObject(json, "threshold", m.threshold);
    add_dbfs("input_dbfs", m.input_mean_square);
    add_dbfs("input_peak_dbfs", m.input_mean_square_peak);
    add_age("last_feed_age_ms", m.last_feed_us);
    add_age("last_invoke_age_ms", m.last_invoke_us);
    add_age("last_detection_age_ms", m.last_detection_us);
    char* text = cJSON_PrintUnformatted(json);
    cJSON_Delete(json);
    if (!text) { Reply(req, "503 Service Unavailable", "{\"error\":\"low memory\"}"); return ESP_OK; }
    Reply(req, "200 OK", text);
    cJSON_free(text);
    return ESP_OK;
}
esp_err_t ReadWakeModel(httpd_req_t* req) { return SendWakeModel(req); }
esp_err_t ReadDetectorWav(httpd_req_t* req) {
    if (!wake_model::IsMicro(wake_model::GetStatus().active)) {
        Reply(req, "409 Conflict", "{\"error\":\"microWakeWord is not active\"}");
        return ESP_OK;
    }
    constexpr size_t capacity = micro_wake_word::CaptureSamples;
    constexpr size_t header = micro_wake_word::WavHeaderBytes;
    auto* bytes = static_cast<uint8_t*>(heap_caps_malloc(
        header + capacity * sizeof(int16_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    if (!bytes) {
        Reply(req, "503 Service Unavailable", "{\"error\":\"audio snapshot allocation failed\"}");
        return ESP_OK;
    }
    const size_t count = micro_wake_word::CopyRecentAudio(
        reinterpret_cast<int16_t*>(bytes + header), capacity);
    // Snapshot copy has released engine_mutex before any HTTP transmission.
    if (!count) {
        heap_caps_free(bytes);
        Reply(req, "409 Conflict", "{\"error\":\"no detector PCM available\"}");
        return ESP_OK;
    }
    micro_wake_word::WriteWavHeader(bytes, count);
    httpd_resp_set_type(req, "audio/wav");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    httpd_resp_set_hdr(req, "Content-Disposition", "attachment; filename=stackchan-detector.wav");
    const esp_err_t result = httpd_resp_send(req, reinterpret_cast<const char*>(bytes),
                                           header + count * sizeof(int16_t));
    heap_caps_free(bytes);
    return result;
}

esp_err_t ReadTrainingRecording(httpd_req_t* req) {
    const auto r = micro_wake_word::GetRecordingStatus();
    char body[256];
    std::snprintf(body, sizeof(body),
        "{\"samples\":%u,\"target_samples\":%u,\"recording\":%s,\"available\":%s,\"can_start\":%s,\"reason\":\"%s\"}",
        static_cast<unsigned>(r.samples), static_cast<unsigned>(r.target_samples),
        r.recording ? "true" : "false", r.available ? "true" : "false",
        r.can_start ? "true" : "false", r.reason);
    Reply(req, "200 OK", body);
    return ESP_OK;
}
esp_err_t WriteTrainingRecording(httpd_req_t* req) {
    if (!stackchan::web::HasJsonContentType(req)) {
        Reply(req, "415 Unsupported Media Type", "{\"error\":\"JSON required\"}"); return ESP_OK;
    }
    char body[64]{};
    if (req->content_len < 1 || req->content_len >= sizeof(body) ||
        !stackchan::web::ReadBody(req, body, sizeof(body))) {
        Reply(req, "400 Bad Request", "{\"error\":\"invalid size\"}"); return ESP_OK;
    }
    cJSON* root = cJSON_ParseWithLength(body, req->content_len);
    const cJSON* value = root ? cJSON_GetObjectItemCaseSensitive(root, "seconds") : nullptr;
    const int seconds = cJSON_IsNumber(value) ? value->valueint : -2;
    const bool valid = cJSON_IsNumber(value) && value->valuedouble == seconds &&
        (seconds == -1 || seconds == 0 || seconds == 5 || seconds == 10 || seconds == 30 || seconds == 60);
    cJSON_Delete(root);
    if (!valid) { Reply(req, "400 Bad Request", "{\"error\":\"invalid seconds\"}"); return ESP_OK; }
    esp_err_t err = ESP_OK;
    if (seconds == -1) err = micro_wake_word::DiscardRecording();
    else if (!seconds) micro_wake_word::StopRecording();
    else if (!wake_model::IsMicro(wake_model::GetStatus().active)) err = ESP_ERR_INVALID_STATE;
    else err = micro_wake_word::StartRecording(static_cast<unsigned>(seconds));
    if (err == ESP_ERR_NO_MEM) {
        Reply(req, "503 Service Unavailable", "{\"error\":\"PSRAM insufficient; choose a shorter recording\"}"); return ESP_OK;
    }
    if (err != ESP_OK) {
        Reply(req, "409 Conflict", "{\"error\":\"recording unavailable or detector not waiting\"}"); return ESP_OK;
    }
    return ReadTrainingRecording(req);
}
esp_err_t ReadTrainingWav(httpd_req_t* req) {
    size_t size = 0;
    const auto* data = micro_wake_word::BeginRecordingDownload(size);
    if (!data) { Reply(req, "409 Conflict", "{\"error\":\"no completed recording\"}"); return ESP_OK; }
    httpd_resp_set_type(req, "audio/wav");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    httpd_resp_set_hdr(req, "Content-Disposition", "attachment; filename=stackchan-training.wav");
    // Borrow immutable PSRAM; no mutex held while transmitting.
    const esp_err_t result = httpd_resp_send(req, reinterpret_cast<const char*>(data), size);
    micro_wake_word::EndRecordingDownload(result == ESP_OK);
    return result;
}
esp_err_t WriteWakeModel(httpd_req_t* req) {
    if (!stackchan::web::HasJsonContentType(req)) {
        Reply(req, "415 Unsupported Media Type", "{\"error\":\"JSON required\"}"); return ESP_OK;
    }
    char body[128]{};
    if (req->content_len < 1 || req->content_len >= sizeof(body) ||
        !stackchan::web::ReadBody(req, body, sizeof(body))) {
        Reply(req, "400 Bad Request", "{\"error\":\"invalid size\"}"); return ESP_OK;
    }
    cJSON* root = cJSON_ParseWithLength(body, req->content_len);
    const cJSON* model = root ? cJSON_GetObjectItemCaseSensitive(root, "model") : nullptr;
    const bool valid = cJSON_IsString(model) && wake_model::IsSupportedModel(model->valuestring);
    const bool saved = valid && wake_model::Select(model->valuestring);
    cJSON_Delete(root);
    if (!valid) { Reply(req, "400 Bad Request", "{\"error\":\"unsupported model\"}"); return ESP_OK; }
    if (!saved) { Reply(req, "500 Internal Server Error", "{\"error\":\"NVS save failed\"}"); return ESP_OK; }
    return SendWakeModel(req);
}
esp_err_t UploadWakeModel(httpd_req_t* req) {
    // Body: 1-byte name length + name + .tflite bytes (same framing as S3).
    constexpr size_t kMaxBody = 1 + 63 + micro_wake_word::MaxModelBytes;
    if (req->content_len < 1 + 1 + 16 || req->content_len > kMaxBody) {
        Reply(req, "413 Payload Too Large", "{\"error\":\"invalid size\"}"); return ESP_OK;
    }
    // Single PSRAM copy: receive the body at an offset that leaves the
    // model bytes 16-byte aligned, so validation borrows this buffer
    // instead of allocating a second aligned copy (S3 lesson).
    auto* buf = static_cast<uint8_t*>(heap_caps_aligned_alloc(
        16, req->content_len + 16, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    if (!buf) { Reply(req, "503 Service Unavailable", "{\"error\":\"PSRAM unavailable\"}"); return ESP_OK; }
    const int64_t deadline = esp_timer_get_time() + 30000000;
    auto recv_exact = [&](uint8_t* dest, size_t length) {
        size_t received = 0;
        while (received < length && esp_timer_get_time() < deadline) {
            const int count = httpd_req_recv(req, reinterpret_cast<char*>(dest) + received,
                                             length - received);
            if (count == HTTPD_SOCK_ERR_TIMEOUT) continue;
            if (count <= 0) return false;
            received += static_cast<size_t>(count);
        }
        return received == length;
    };
    uint8_t name_len_byte = 0;
    if (!recv_exact(&name_len_byte, 1)) {
        Reply(req, "408 Request Timeout", "{\"error\":\"request body timeout\"}");
        heap_caps_free(buf);
        return ESP_OK;
    }
    const size_t name_len = name_len_byte;
    const size_t body_offset = (16 - ((1 + name_len) % 16)) % 16;
    uint8_t* body = buf + body_offset;
    body[0] = name_len_byte;
    esp_err_t result = ESP_OK;
    const char* detail = nullptr;
    if (!recv_exact(body + 1, req->content_len - 1)) {
        Reply(req, "408 Request Timeout", "{\"error\":\"request body timeout\"}");
        heap_caps_free(buf);
        return ESP_OK;
    }
    char name[micro_wake_word::NameBytes]{};
    const bool framing = name_len >= 1 && name_len < sizeof(name) &&
                         1 + name_len + 16 <= req->content_len;
    if (framing) {
        std::memcpy(name, body + 1, name_len);
        name[name_len] = '\0';
        const size_t model_size = req->content_len - (1 + name_len);
        if (!wake_model::RegisterMicro(name, body + 1 + name_len, model_size, &detail))
            result = ESP_FAIL;
    } else {
        detail = "framing";
        result = ESP_FAIL;
    }
    heap_caps_free(buf);
    if (result != ESP_OK) {
        char response[128]{};
        std::snprintf(response, sizeof(response), "{\"error\":\"model registration failed: %s\"}",
                      detail ? detail : "unknown");
        Reply(req, "400 Bad Request", response);
        return ESP_OK;
    }
    return SendWakeModel(req);
}
#endif  // CONFIG_WAKE_WORD_SWITCHING
struct MonitoredPost {
    const char* name;
    esp_err_t (*handler)(httpd_req_t*);
};
esp_err_t MonitorPost(httpd_req_t* req) {
    auto* route = static_cast<MonitoredPost*>(req->user_ctx);
    if (!route || !route->handler) return ESP_ERR_INVALID_ARG;
    const unsigned before = static_cast<unsigned>(uxTaskGetStackHighWaterMark(nullptr));
    ESP_LOGI(TAG, "[HTTPD_STACK] route=%s phase=before min_free_bytes=%u", route->name, before);
    const esp_err_t result = route->handler(req);
    const unsigned after = static_cast<unsigned>(uxTaskGetStackHighWaterMark(nullptr));
    if (after < 1024) {
        ESP_LOGW(TAG, "[HTTPD_STACK] route=%s phase=after min_free_bytes=%u result=%s",
                 route->name, after, esp_err_to_name(result));
    } else {
        ESP_LOGI(TAG, "[HTTPD_STACK] route=%s phase=after min_free_bytes=%u result=%s",
                 route->name, after, esp_err_to_name(result));
    }
    return result;
}

class WebConfigController {
public:
    bool IsReady() const { return ready.load(); }
    bool Start();
private:
    httpd_handle_t server = nullptr;
    std::atomic<bool> attempted{false};
    std::atomic<bool> ready{false};
    uint32_t last_attempt_ms = 0;
};
static WebConfigController web_controller;
bool IsReady() { return web_controller.IsReady(); }

bool WebConfigController::Start() {
    // Only called by Application's main event loop, before activation or
    // on a later retry. Never compete with the Wi-Fi provisioning HTTPD.
    if (attempted.load()) return true;
    auto& wifi = WifiManager::GetInstance();
    if (!wifi.IsInitialized() || !wifi.IsConnected() || wifi.IsConfigMode()) return false;
    const uint32_t now = GetHAL().millis();
    if (last_attempt_ms && uint32_t(now - last_attempt_ms) < 30000) return false;
    last_attempt_ms = now;
    const size_t free_bytes = heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    const size_t largest = heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    const size_t psram = heap_caps_get_free_size(MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    ESP_LOGI(TAG, "network-ready start: internal_free=%u largest=%u psram=%u",
             static_cast<unsigned>(free_bytes), static_cast<unsigned>(largest),
             static_cast<unsigned>(psram));
    if (free_bytes < MIN_FREE_INTERNAL || largest < MIN_LARGEST_INTERNAL ||
        psram < MIN_FREE_PSRAM) {
        ESP_LOGW(TAG, "web start deferred: insufficient heap; will retry when safe");
        return false;
    }
    if (attempted.exchange(true)) return true;
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.server_port = 80;
    config.stack_size = 8192;
    // IDF 6.1 supports allocating the HTTP server task stack from PSRAM.
    // Keep the HTTPD/lwIP kernel and DMA-only allocations on their default heaps.
    config.task_caps = MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT;
#if CONFIG_WAKE_WORD_SWITCHING
    config.max_uri_handlers = 30;
#else
    config.max_uri_handlers = 23;
#endif
    config.max_open_sockets = 4;
    const esp_err_t err = httpd_start(&server, &config);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "port 80 start failed: %s (internal=%u largest=%u psram=%u)",
                 esp_err_to_name(err),
                 static_cast<unsigned>(heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT)),
                 static_cast<unsigned>(heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT)),
                 static_cast<unsigned>(heap_caps_get_free_size(MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT)));
        server = nullptr;
        attempted.store(false);
        return false;
    }
    // Static route descriptors stay valid for the lifetime of the HTTP server.
    static MonitoredPost posts[] = {
        {"schedule", WriteConfig},
        {"action", TriggerAction},
        {"voice", WriteVoice},
        {"voice_test", TriggerVoiceTest},
        {"quiet", WriteQuiet},
        {"environment", WriteEnvironment},
        {"wifi", stackchan::wifi::web::WriteSettings},
        {"setup", setup_web::Write},
        {"perception", WritePerception},
        {"sensors", WriteSensors},
        {"detection_test", WriteDetectionTest},
#if CONFIG_WAKE_WORD_SWITCHING
        {"wake_model", WriteWakeModel},
        {"wake_model_upload", UploadWakeModel},
        {"wake_recording", WriteTrainingRecording},
#endif
    };
    httpd_uri_t page{};
    page.uri = "/"; page.method = HTTP_GET; page.handler = Page;
    httpd_uri_t face_monitor{};
    face_monitor.uri = "/face-monitor"; face_monitor.method = HTTP_GET; face_monitor.handler = FaceMonitor;
    httpd_uri_t logs{};
    logs.uri = "/api/stage1/logs"; logs.method = HTTP_GET; logs.handler = ReadLogs;
    httpd_uri_t read{};
    read.uri = "/api/stage1"; read.method = HTTP_GET; read.handler = ReadConfig;
    httpd_uri_t write{};
    write.uri = "/api/stage1"; write.method = HTTP_POST; write.handler = MonitorPost; write.user_ctx = &posts[0];
    httpd_uri_t action{};
    action.uri = "/api/stage1/action"; action.method = HTTP_POST; action.handler = MonitorPost; action.user_ctx = &posts[1];
    httpd_uri_t voice_read{};
    voice_read.uri = "/api/stage1/voice"; voice_read.method = HTTP_GET; voice_read.handler = ReadVoice;
    httpd_uri_t voice_write{};
    voice_write.uri = "/api/stage1/voice"; voice_write.method = HTTP_POST; voice_write.handler = MonitorPost; voice_write.user_ctx = &posts[2];
    httpd_uri_t voice_test{};
    voice_test.uri = "/api/stage1/voice/test"; voice_test.method = HTTP_POST; voice_test.handler = MonitorPost; voice_test.user_ctx = &posts[3];
    httpd_uri_t quiet_read{};
    quiet_read.uri = "/api/stage1/quiet"; quiet_read.method = HTTP_GET; quiet_read.handler = ReadQuiet;
    httpd_uri_t quiet_write{};
    quiet_write.uri = "/api/stage1/quiet"; quiet_write.method = HTTP_POST; quiet_write.handler = MonitorPost; quiet_write.user_ctx = &posts[4];
    httpd_uri_t environment_read{};
    environment_read.uri = "/api/stage1/environment"; environment_read.method = HTTP_GET;
    environment_read.handler = ReadEnvironment;
    httpd_uri_t environment_write{};
    environment_write.uri = "/api/stage1/environment"; environment_write.method = HTTP_POST;
    environment_write.handler = MonitorPost; environment_write.user_ctx = &posts[5];
    httpd_uri_t wifi_read{};
    wifi_read.uri = "/api/stage1/wifi"; wifi_read.method = HTTP_GET;
    wifi_read.handler = stackchan::wifi::web::ReadSettings;
    httpd_uri_t wifi_write{};
    wifi_write.uri = "/api/stage1/wifi"; wifi_write.method = HTTP_POST;
    wifi_write.handler = MonitorPost; wifi_write.user_ctx = &posts[6];
    httpd_uri_t setup_read{};
    setup_read.uri = "/api/stage1/setup"; setup_read.method = HTTP_GET;
    setup_read.handler = setup_web::Read;
    httpd_uri_t setup_write{};
    setup_write.uri = "/api/stage1/setup"; setup_write.method = HTTP_POST;
    setup_write.handler = MonitorPost; setup_write.user_ctx = &posts[7];
    httpd_uri_t perception_read{};
    perception_read.uri = "/api/stage1/perception"; perception_read.method = HTTP_GET; perception_read.handler = ReadPerception;
    httpd_uri_t perception_write{};
    perception_write.uri = "/api/stage1/perception"; perception_write.method = HTTP_POST; perception_write.handler = MonitorPost; perception_write.user_ctx = &posts[8];
    httpd_uri_t detection_test_read{};
    detection_test_read.uri="/api/stage1/perception/test"; detection_test_read.method=HTTP_GET; detection_test_read.handler=ReadDetectionTest;
    httpd_uri_t detection_test_write{};
    detection_test_write.uri="/api/stage1/perception/test"; detection_test_write.method=HTTP_POST; detection_test_write.handler=MonitorPost; detection_test_write.user_ctx=&posts[10];
    httpd_uri_t sensors_read{};
    sensors_read.uri = "/api/stage1/sensors"; sensors_read.method = HTTP_GET; sensors_read.handler = ReadSensors;
    httpd_uri_t sensors_write{};
    sensors_write.uri = "/api/stage1/sensors"; sensors_write.method = HTTP_POST; sensors_write.handler = MonitorPost; sensors_write.user_ctx = &posts[9];
#if CONFIG_WAKE_WORD_SWITCHING
    httpd_uri_t wake_model_read{};
    wake_model_read.uri = "/api/stage1/wake-model"; wake_model_read.method = HTTP_GET; wake_model_read.handler = ReadWakeModel;
    httpd_uri_t detector_wav{};
    detector_wav.uri = "/api/stage1/wake-model/pcm.wav"; detector_wav.method = HTTP_GET; detector_wav.handler = ReadDetectorWav;
    httpd_uri_t recording_read{};
    recording_read.uri = "/api/stage1/wake-model/recording"; recording_read.method = HTTP_GET; recording_read.handler = ReadTrainingRecording;
    httpd_uri_t recording_write{};
    recording_write.uri = "/api/stage1/wake-model/recording"; recording_write.method = HTTP_POST; recording_write.handler = MonitorPost; recording_write.user_ctx = &posts[13];
    httpd_uri_t recording_wav{};
    recording_wav.uri = "/api/stage1/wake-model/recording.wav"; recording_wav.method = HTTP_GET; recording_wav.handler = ReadTrainingWav;
    httpd_uri_t wake_model_write{};
    wake_model_write.uri = "/api/stage1/wake-model"; wake_model_write.method = HTTP_POST; wake_model_write.handler = MonitorPost; wake_model_write.user_ctx = &posts[11];
    httpd_uri_t wake_model_upload{};
    wake_model_upload.uri = "/api/stage1/wake-model/upload"; wake_model_upload.method = HTTP_POST; wake_model_upload.handler = MonitorPost; wake_model_upload.user_ctx = &posts[12];
#endif
    if (httpd_register_uri_handler(server, &detection_test_read) != ESP_OK ||
        httpd_register_uri_handler(server, &detection_test_write) != ESP_OK ||
        httpd_register_uri_handler(server, &sensors_read) != ESP_OK ||
        httpd_register_uri_handler(server, &sensors_write) != ESP_OK ||
        httpd_register_uri_handler(server, &perception_read) != ESP_OK ||
        httpd_register_uri_handler(server, &perception_write) != ESP_OK ||
        httpd_register_uri_handler(server, &page) != ESP_OK ||
        httpd_register_uri_handler(server, &face_monitor) != ESP_OK ||
        httpd_register_uri_handler(server, &logs) != ESP_OK ||
        httpd_register_uri_handler(server, &read) != ESP_OK ||
        httpd_register_uri_handler(server, &write) != ESP_OK ||
        httpd_register_uri_handler(server, &action) != ESP_OK ||
        httpd_register_uri_handler(server, &voice_read) != ESP_OK ||
        httpd_register_uri_handler(server, &voice_write) != ESP_OK ||
        httpd_register_uri_handler(server, &voice_test) != ESP_OK ||
        httpd_register_uri_handler(server, &quiet_read) != ESP_OK ||
        httpd_register_uri_handler(server, &quiet_write) != ESP_OK ||
        httpd_register_uri_handler(server, &environment_read) != ESP_OK ||
        httpd_register_uri_handler(server, &environment_write) != ESP_OK ||
        httpd_register_uri_handler(server, &wifi_read) != ESP_OK ||
        httpd_register_uri_handler(server, &wifi_write) != ESP_OK ||
        httpd_register_uri_handler(server, &setup_read) != ESP_OK ||
        httpd_register_uri_handler(server, &setup_write) != ESP_OK
#if CONFIG_WAKE_WORD_SWITCHING
        || httpd_register_uri_handler(server, &wake_model_read) != ESP_OK
        || httpd_register_uri_handler(server, &detector_wav) != ESP_OK
        || httpd_register_uri_handler(server, &recording_read) != ESP_OK
        || httpd_register_uri_handler(server, &recording_write) != ESP_OK
        || httpd_register_uri_handler(server, &recording_wav) != ESP_OK ||
        httpd_register_uri_handler(server, &wake_model_write) != ESP_OK ||
        httpd_register_uri_handler(server, &wake_model_upload) != ESP_OK
#endif
        ) {
        ESP_LOGE(TAG, "URI registration failed");
        httpd_stop(server);
        server = nullptr;
        attempted.store(false);
        return false;
    }
    ready.store(true);
    ESP_LOGI(TAG, "ready: port=80 internal_free=%u largest=%u psram=%u",
             static_cast<unsigned>(heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT)),
             static_cast<unsigned>(heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT)),
             static_cast<unsigned>(heap_caps_get_free_size(MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT)));
    return true;
}
bool Start() { return web_controller.Start(); }
}
