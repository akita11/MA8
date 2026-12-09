#include "web_ui.h"

#include <WebServer.h>
#include <WiFi.h>

#include "config.h"
#include "log.h"
#include "schedule.h"

namespace web_ui {

static WebServer* s_srv = nullptr;
static Callbacks s_cb = {};
static bool s_active = false;
static uint32_t s_last_req = 0;
static char s_ssid[16] = "";

#define WEB_STR2(x) #x
#define WEB_STR(x) WEB_STR2(x)

static const char kPage[] = R"HTML(<!DOCTYPE html>
<html lang="ja"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>MA8</title>
<style>
body{font-family:sans-serif;margin:0;padding:8px;background:#f4f4f4;color:#222}
h1{font-size:1.2em;margin:4px 0 8px}
.card{background:#fff;border-radius:8px;padding:8px 10px;margin-bottom:10px;box-shadow:0 1px 3px #0002}
.card h2{font-size:1em;margin:0 0 6px}
table{border-collapse:collapse;width:100%}
td{padding:2px 4px;vertical-align:middle}
td.k{color:#666;white-space:nowrap;width:7em}
button{font-size:1em;padding:8px 12px;margin:4px 4px 4px 0;border-radius:6px;border:1px solid #888;background:#fff}
button.p{background:#1565c0;color:#fff;border-color:#1565c0}
button.w{background:#c62828;color:#fff;border-color:#c62828}
.ent{border-top:1px solid #ddd;padding:6px 0}
.days label{display:inline-block;margin-right:6px}
input[type=time],input[type=number]{font-size:1em}
input[type=number]{width:5em}
.ng{color:#c62828}.ok{color:#2e7d32}
#msg{min-height:1.2em;color:#1565c0}
</style></head><body>
<h1>MA8 8ch レコーダ</h1>
<div class="card"><h2>状態</h2><table>
<tr><td class="k">時刻</td><td id="time">-</td></tr>
<tr><td class="k">時刻ソース</td><td id="tsrc">-</td></tr>
<tr><td class="k">録音</td><td id="rec">-</td></tr>
<tr><td class="k">モード</td><td id="mode">-</td></tr>
<tr><td class="k">次の予約</td><td id="next">-</td></tr>
</table>
<button id="btime" onclick="setTime()" style="display:none">スマホの時刻を設定</button>
</div>
<div class="card"><h2>GPS</h2><table id="gps"></table></div>
<div class="card"><h2>IMU（傾き。この画面の間だけ 2 秒ごとに測定、ふだんはスリープ）</h2><table id="imu"></table>
<button onclick="post('/api/measure','','GPS/IMU 取得を開始しました')">今すぐ GPS / IMU 取得</button></div>
<div class="card"><h2>スケジュール録音</h2>
<label><input type="checkbox" id="sen"> スケジュール録音を有効にする</label>
<div id="ents"></div>
<button onclick="addEnt()">＋ 追加</button>
<button class="p" onclick="save()">保存</button>
<div style="font-size:.85em;color:#666">開始時刻は現地時刻。長さが日付をまたぐ場合は開始した日の曜日で指定。録音中は SD に記録し、Wi-Fi 中は録音しません。</div>
</div>
<div id="msg"></div>
<button class="w" onclick="if(confirm('Wi-Fi を終了しますか？'))post('/api/exit','','Wi-Fi を終了しました。この画面は閉じてください。')">Wi-Fi を終了</button>
<script>
const DN=['日','月','火','水','木','金','土'];
let ents=[],loaded=false,dirty=false;
function $(i){return document.getElementById(i)}
function msg(s){$('msg').textContent=s}
function row(k,v){return '<tr><td class="k">'+k+'</td><td>'+v+'</td></tr>'}
function hm(m){return String(Math.floor(m/60)).padStart(2,'0')+':'+String(m%60).padStart(2,'0')}
function post(u,b,ok){fetch(u,{method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded'},body:b})
 .then(r=>r.text().then(t=>msg(r.ok?(ok||t):'エラー: '+t))).catch(e=>msg('通信エラー'))}
function setTime(){post('/api/time','t='+Math.floor(Date.now()/1000),'時刻を設定しました')}
function render(){
 let h='';
 ents.forEach((e,i)=>{
  h+='<div class="ent"><label><input type="checkbox" '+(e.on?'checked':'')+' onchange="ents['+i+'].on=this.checked?1:0;dirty=true"> 有効</label> ';
  h+='開始 <input type="time" value="'+hm(e.start)+'" onchange="let p=this.value.split(\':\');ents['+i+'].start=p[0]*60+ +p[1];dirty=true"> ';
  h+='長さ <input type="number" min="1" max="1440" value="'+e.len+'" onchange="ents['+i+'].len=+this.value;dirty=true"> 分 ';
  h+='<button onclick="ents.splice('+i+',1);dirty=true;render()">削除</button><div class="days">';
  for(let d=0;d<7;d++)h+='<label><input type="checkbox" '+((e.days>>d)&1?'checked':'')+' onchange="ents['+i+'].days^='+(1<<d)+';dirty=true">'+DN[d]+'</label>';
  h+='</div></div>';
 });
 $('ents').innerHTML=h||'<div class="ent">予約なし</div>';
}
function addEnt(){if(ents.length>=)HTML" WEB_STR(SCHED_MAX) R"HTML(){msg('これ以上追加できません');return}ents.push({on:1,days:127,start:300,len:60});dirty=true;render()}
function save(){
 for(const e of ents){if(!(e.len>=1&&e.len<=1440)){msg('長さは 1〜1440 分');return}}
 const s=ents.map(e=>[e.on,e.days,e.start,e.len].join(',')).join(';');
 fetch('/api/schedule',{method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded'},
  body:'en='+($('sen').checked?1:0)+'&s='+encodeURIComponent(s)})
 .then(r=>r.text().then(t=>{msg(r.ok?'保存しました':'エラー: '+t);if(r.ok)dirty=false}));
}
function upd(){
 fetch('/api/status').then(r=>r.json()).then(j=>{
  $('time').innerHTML=j.tvalid?j.time:'<span class="ng">未設定（GPS 待ち）</span>';
  $('tsrc').textContent=j.tsrc;
  $('btime').style.display=j.tsrc=='GPS'?'none':'';
  $('rec').innerHTML=j.rec?'<span class="ng">● 録音中</span> '+j.file:'停止'+(j.acq?'（GPS/IMU 取得中）':'');
  $('mode').textContent=j.mode;
  $('next').textContent=j.sched.next||'-';
  let g=j.gps;
  $('gps').innerHTML=!g.use?row('','未使用（USE_GPS 0）'):
   row('電源',g.on?'ON（測位中）':'省電力（次の測定まで約 '+Math.max(0,Math.round(g.nextS/60))+' 分）')+
   row(g.on?'測位':'前回の測位',g.valid?'<span class="ok">OK</span>':'<span class="ng">未測位</span>')+
   row('緯度 / 経度',g.valid?g.lat.toFixed(6)+', '+g.lon.toFixed(6):'-')+
   row('高度',g.valid?g.alt.toFixed(1)+' m':'-')+
   row('衛星数 / HDOP',g.sats+' / '+g.hdop.toFixed(1))+
   row('最終時刻合わせ',g.sync||'-')+row('受信',g.nmea+' 文 ('+g.baud+' bps)');
  let m=j.imu;
  $('imu').innerHTML=!m.use?row('','未使用（USE_IMU 0）'):!m.ok?row('','<span class="ng">応答なし</span>'):
   row('ピッチ / ロール',m.pitch.toFixed(2)+'° / '+m.roll.toFixed(2)+'°')+
   row('傾き（Z 軸）',m.tilt.toFixed(2)+'°')+
   row('加速度 [g]',m.ax.toFixed(3)+', '+m.ay.toFixed(3)+', '+m.az.toFixed(3))+
   row('温度',m.temp.toFixed(1)+' ℃')+row('最終記録',m.at||'-');
  if(!loaded||!dirty){
   $('sen').checked=!!j.sched.en;
   ents=j.sched.list?j.sched.list.split(';').map(x=>{let a=x.split(',').map(Number);return{on:a[0],days:a[1],start:a[2],len:a[3]}}):[];
   render();loaded=true;
  }
 }).catch(e=>{});
}
$('sen').onchange=()=>dirty=true;
upd();setInterval(upd,2000);
</script></body></html>
)HTML";

static void touch() { s_last_req = millis(); }

static void handleRoot() {
    touch();
    s_srv->send(200, "text/html; charset=utf-8", kPage);
}

static void handleStatus() {
    touch();
    String js;
    js.reserve(1024);
    if (s_cb.statusJson) s_cb.statusJson(js);
    s_srv->sendHeader("Cache-Control", "no-store");
    s_srv->send(200, "application/json", js);
}

static void handleSchedule() {
    touch();
    bool en = s_srv->arg("en") == "1";
    String s = s_srv->arg("s");
    if (!schedule::fromText(s.c_str(), en)) {
        s_srv->send(400, "text/plain; charset=utf-8", "スケジュールの形式が正しくありません");
        return;
    }
    if (!schedule::save()) {
        s_srv->send(500, "text/plain; charset=utf-8", "保存に失敗しました (NVS)");
        return;
    }
    logf("schedule saved from Wi-Fi: en=%d %s", en ? 1 : 0, s.c_str());
    if (s_cb.scheduleSaved) s_cb.scheduleSaved();
    s_srv->send(200, "text/plain", "ok");
}

static void handleMeasure() {
    touch();
    if (s_cb.measure) s_cb.measure();
    s_srv->send(200, "text/plain", "ok");
}

static void handleTime() {
    touch();
    long long t = atoll(s_srv->arg("t").c_str());
    if (t < 1704067200LL || !s_cb.setTime || !s_cb.setTime((time_t)t)) {
        s_srv->send(409, "text/plain; charset=utf-8", "GPS の時刻を使っているので設定しません");
        return;
    }
    s_srv->send(200, "text/plain", "ok");
}

static void handleExit() {
    touch();
    s_srv->send(200, "text/plain", "ok");
    if (s_cb.exitRequest) s_cb.exitRequest();  // stop() runs later from loop, after this reply
}

bool start(const Callbacks& cb) {
    if (s_active) return true;
    s_cb = cb;
    uint32_t t0 = millis();
    WiFi.setPins(PIN_WIFI_SDIO_CLK, PIN_WIFI_SDIO_CMD, PIN_WIFI_SDIO_D0, PIN_WIFI_SDIO_D1, PIN_WIFI_SDIO_D2,
                 PIN_WIFI_SDIO_D3, PIN_WIFI_RESET);
    if (!WiFi.mode(WIFI_AP)) {
        logf("Wi-Fi: start failed (add-on module?)");
        WiFi.mode(WIFI_OFF);
        return false;
    }
    uint8_t mac[6] = {};
    WiFi.softAPmacAddress(mac);
    snprintf(s_ssid, sizeof(s_ssid), "MA8-%02X%02X", mac[4], mac[5]);
    if (!WiFi.softAP(s_ssid, WIFI_AP_PASS)) {
        logf("Wi-Fi: access point failed");
        WiFi.mode(WIFI_OFF);
        return false;
    }
    if (!s_srv) {
        s_srv = new WebServer(80);
        s_srv->on("/", HTTP_GET, handleRoot);
        s_srv->on("/api/status", HTTP_GET, handleStatus);
        s_srv->on("/api/schedule", HTTP_POST, handleSchedule);
        s_srv->on("/api/measure", HTTP_POST, handleMeasure);
        s_srv->on("/api/time", HTTP_POST, handleTime);
        s_srv->on("/api/exit", HTTP_POST, handleExit);
        s_srv->onNotFound([]() {  // any other URL -> the page
            s_srv->sendHeader("Location", "http://192.168.4.1/");
            s_srv->send(302, "text/plain", "");
        });
    }
    s_srv->begin();
    s_active = true;
    touch();
    logf("Wi-Fi: access point %s (password %s), http://%s/ (%lu ms)", s_ssid, WIFI_AP_PASS,
         WiFi.softAPIP().toString().c_str(), (unsigned long)(millis() - t0));
    return true;
}

void stop() {
    if (!s_active) return;
    s_srv->stop();
    WiFi.softAPdisconnect(true);
    WiFi.mode(WIFI_OFF);
    s_active = false;
    logf("Wi-Fi: off");
}

void poll() {
    if (s_active) s_srv->handleClient();
}

bool active() { return s_active; }
uint32_t lastRequestMs() { return s_last_req; }
const char* ssid() { return s_ssid; }

}  // namespace web_ui
