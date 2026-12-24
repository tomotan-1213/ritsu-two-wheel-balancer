// ブラウザに出す調整画面（ESP32 が配る。外部のファイルは読まないので、ネットにつながっていなくても使える）
// 手元で見た目を確かめるときは、この中の HTML をファイルに書き出し、末尾に ?demo を付けて開く（シミュレーションの値が流れる）
#pragma once
static const char PAGE_HTML[] = R"HTML(<!DOCTYPE html>
<html lang="ja"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>倒立振子の調整</title>
<style>
[hidden]{display:none!important}
body{font-family:system-ui,"Noto Sans JP",sans-serif;margin:0;background:#f6f6f4;color:#222}
header{display:flex;align-items:center;gap:12px;flex-wrap:wrap;padding:10px 16px;background:#fff;border-bottom:1px solid #ddd}
h1{font-size:18px;margin:0 8px 0 0}
#state{font-weight:bold;padding:4px 10px;border-radius:4px;background:#eee}
#state.run{background:#d8f0dc}#state.bad{background:#f8d7d3}
.meta{color:#555;font-size:14px}
main{max-width:980px;margin:0 auto;padding:12px 16px}
.bar{display:flex;gap:8px;flex-wrap:wrap;margin:8px 0 12px}
button{font-size:16px;padding:10px 18px;border:1px solid #999;border-radius:4px;background:#fff;cursor:pointer;min-height:44px}
#stop{background:#c62828;color:#fff;border-color:#c62828;font-weight:bold}
#start{background:#2e7d32;color:#fff;border-color:#2e7d32}
canvas{width:100%;height:260px;background:#fff;border:1px solid #ddd}
.legend{font-size:13px;color:#555;margin:4px 0 12px}.legend b{display:inline-block;width:14px;height:3px;vertical-align:middle;margin:0 4px 0 10px}
section{background:#fff;border:1px solid #ddd;border-radius:4px;padding:10px 14px;margin-bottom:12px}
h2{font-size:15px;margin:0 0 6px}
.hint{font-size:13px;color:#666;margin:0 0 8px}
.row{display:grid;grid-template-columns:150px 1fr 90px;gap:10px;align-items:center;margin:6px 0}
.row input[type=number]{font-size:15px;padding:4px;width:80px}
.row input[type=range]{width:100%}
.row.err input[type=number]{border:2px solid #c62828}
.mode label{display:flex;align-items:center;gap:8px;margin:6px 0;font-size:16px;min-height:36px}.mode input{width:20px;height:20px}
.flags label{display:inline-flex;align-items:center;gap:6px;margin:4px 16px 4px 0;font-size:15px}
.pad{display:grid;grid-template-columns:repeat(3,88px);gap:6px;margin:6px 0 10px}.pad button{padding:10px 0;user-select:none;touch-action:none}.pad button.on{background:#d8e8f8}
#msg{font-size:14px;color:#2e7d32;min-height:1.2em}
@media(max-width:560px){.row{grid-template-columns:1fr 80px}.row input[type=range]{grid-column:1/3;order:3}}
</style></head><body>
<header><h1>倒立振子の調整</h1><span id="state">接続中…</span>
<span class="meta" id="modename"></span><span class="meta">電池 <span id="bat">–</span> V</span><span class="meta">傾き <span id="ang">–</span> 度</span><span class="meta">外乱 <span id="dist">–</span></span></header>
<main>
<div class="bar"><button id="stop">停止</button><button id="start">開始</button>
<button id="save">保存</button><button id="defaults">初期化</button><span id="msg"></span></div>
<div class="bar" id="simbar" hidden><button id="pushf">前押し</button><button id="pushb">後ろ押し</button><button id="replace">再配置</button><span class="hint">シミュレーションだけ</span></div>
<canvas id="cv" width="940" height="260"></canvas>
<div class="legend">過去10秒<b style="background:#1f6fb2"></b>傾き<b style="background:#999"></b>目標の傾き（度、左の目盛り）<b style="background:#d9822b"></b>モータ出力（%、右の目盛り）</div>
<section><h2>制御のしかた</h2><div class="mode"><label><input type="radio" name="mode" id="mode0" value="0">PID 制御（2 重ループ）</label><label><input type="radio" name="mode" id="mode1" value="1">状態フィードバック（運動方程式から計算したゲイン。初期値）</label></div><p class="hint">切り替えは［停止］を押してから。次に立てたときから効く。</p></section>
<section class="pid"><h2>傾きの制御（内側）</h2><p class="hint">まず D、次に P を上げ、細かく震えたら下げる。I は最後に少し。</p><div id="inner"></div></section>
<section class="pid"><h2>速度の制御（外側）</h2><p class="hint">立ったまま流れていくときに上げる。0 にすると傾きだけで立つ。</p><div id="outer"></div></section>
<section class="lqr"><h2>状態フィードバックのゲイン</h2><p class="hint">傾き: 上げると倒れにくいが、上げすぎると震える。傾きの速さ: 揺れを抑える。<br>位置: 元の場所へ戻る力。速さ: 流れていくのを止める。まず全体を同じ割合で上げ下げして試す。<br>旋回速度の補正: 指令どおりに曲がらないときに上げる。</p><div id="lqr"></div></section>
<section class="lqr"><h2>走行</h2><p class="hint">矢印キー、または下のボタンを押している間だけ動く。離すと止まる。</p><div class="pad"><span></span><button data-d="f">前へ</button><span></span><button data-d="l">左へ</button><button data-d="b">後ろへ</button><button data-d="r">右へ</button></div><div id="drv"></div></section>
<section><h2>そのほか</h2><div id="other"></div>
<div class="flags" id="flags"></div><p class="hint">向きの反転は、車輪を浮かせて確かめてから変える（docs/build.md）。</p></section>
</main>
<script>
const P=[["kp","P（比例）","inner",0.001],["kd","D（微分）","inner",0.0001],["ki","I（積分）","inner",0.01],
["vkp","P（速度）","outer",0.1],["vki","I（位置）","outer",0.1],
["lq_ang","傾き","lqr",0.001],["lq_rate","傾きの速さ","lqr",0.0001],["lq_pos","位置","lqr",0.1],["lq_vel","速さ","lqr",0.1],["turn_kp","旋回速度の補正","lqr",0.0001],["lq_int","傾きの基準の自動補正（0 で切る）","lqr",0.1],["kf","カルマンフィルタ（0 切る・両輪 1→5→6・片輪 2→3→4、右ほど補正が強い。両輪で坂・外乱に備える 7→8）","lqr",1],
["offset","傾きの基準（度）","other",0.1],["deadband","不感帯の補償","other",0.01],["alpha","ジャイロの重み","other",0.001]];
const F=[["imu_flip","IMU の前後を反転"],["motor_flip_l","左モータを反転"],["motor_flip_r","右モータを反転"],["enc_flip_l","左エンコーダを反転"],["enc_flip_r","右エンコーダを反転"]];
const ST=["待機中（立てると開始）","動作中","転倒（起こすと再開）","停止中","電池残量不足（要充電）"];
let ws,lim={},hist=[],demo=location.search.includes("demo");
const $=id=>document.getElementById(id);
function send(o){if(demo)return;if(ws&&ws.readyState==1)ws.send(JSON.stringify(o));}
function msg(t,bad){$("msg").textContent=t;$("msg").style.color=bad?"#c62828":"#2e7d32";clearTimeout(msg.t);msg.t=setTimeout(()=>$("msg").textContent="",4000);}
for(const [k,label,where,step] of P){const d=document.createElement("div");d.className="row";d.id="r_"+k;
d.innerHTML=`<label for="n_${k}">${label}</label><input type="range" id="s_${k}" step="${step}"><input type="number" id="n_${k}" step="${step}">`;
$(where).appendChild(d);
const s=$("s_"+k),n=$("n_"+k);
s.oninput=()=>{n.value=s.value;};s.onchange=()=>set(k,+s.value);n.onchange=()=>set(k,+n.value);}
for(const [k,label] of F){const l=document.createElement("label");l.innerHTML=`<input type="checkbox" id="f_${k}">${label}`;$("flags").appendChild(l);
$("f_"+k).onchange=e=>set(k,e.target.checked?1:0);}
function set(k,v){const L=lim[k];if(L&&(v<L[0]||v>L[1])){$("r_"+k).classList.add("err");msg(`${v} は範囲外です。${L[0]}〜${L[1]} にしてください`,true);return;}
$("r_"+k)&&$("r_"+k).classList.remove("err");send({set:k,v});if(demo)msg("変更済み");}
const MODES=["PID 制御","状態フィードバック"];let mode=0;
// 走らせる: 押している向きを held に入れ、0.1 秒ごとに送る（ESP32 は 0.5 秒来なければ止める）
const held=new Set(),KEYS={ArrowUp:"f",ArrowDown:"b",ArrowLeft:"l",ArrowRight:"r"};
for(const [k,label,step,lo,hi,v] of [["drv_v","速さ（m/s）",.01,.05,.3,.15],["drv_w","旋回速度（度/秒）",5,30,180,90]]){const d=document.createElement("div");d.className="row";
d.innerHTML=`<label for="n_${k}">${label}</label><input type="range" id="s_${k}" step="${step}" min="${lo}" max="${hi}" value="${v}"><input type="number" id="n_${k}" step="${step}" min="${lo}" max="${hi}" value="${v}">`;
$("drv").appendChild(d);$("s_"+k).oninput=()=>$("n_"+k).value=$("s_"+k).value;$("n_"+k).onchange=()=>$("s_"+k).value=$("n_"+k).value;}
function driveCmd(){const v=+$("n_drv_v").value,w=+$("n_drv_w").value;return {drive:(held.has("f")?v:0)-(held.has("b")?v:0),turn:(held.has("l")?w:0)-(held.has("r")?w:0)};}
function press(d,on){if(mode!=1)return;const had=held.size;on?held.add(d):held.delete(d);document.querySelectorAll(`.pad [data-d="${d}"]`).forEach(b=>b.classList.toggle("on",on));if(had&&!held.size)send({drive:0,turn:0});else if(held.size)send(driveCmd());}
setInterval(()=>{if(held.size)send(driveCmd());},100);
document.querySelectorAll(".pad button").forEach(b=>{b.onpointerdown=()=>press(b.dataset.d,true);b.onpointerup=b.onpointerleave=()=>press(b.dataset.d,false);});
document.addEventListener("keydown",e=>{if(KEYS[e.code]&&e.target.tagName!="INPUT"){e.preventDefault();press(KEYS[e.code],true);}});
document.addEventListener("keyup",e=>{if(KEYS[e.code])press(KEYS[e.code],false);});
window.onblur=()=>{for(const d of [...held])press(d,false);};
$("pushf").onclick=()=>send({cmd:"push",v:5});$("pushb").onclick=()=>send({cmd:"push",v:-5});$("replace").onclick=()=>send({cmd:"reset"});
function showMode(v){mode=v;$("mode"+v).checked=true;$("modename").textContent="制御: "+MODES[v];document.querySelectorAll(".pid").forEach(e=>e.hidden=v!=0);document.querySelectorAll(".lqr").forEach(e=>e.hidden=v!=1);}
for(const v of [0,1])$("mode"+v).onchange=()=>{send({set:"mode",v});if(demo)showMode(v);};
function showParams(p){for(const [k,v] of Object.entries(p)){if(k=="mode"){showMode(v);continue;}if($("f_"+k)){$("f_"+k).checked=v!=0;continue;}
const L=lim[k];if(L){$("s_"+k).min=L[0];$("s_"+k).max=L[1];}$("s_"+k).value=v;$("n_"+k).value=+v.toFixed(4);}}
function telemetry(d){hist.push(d);while(hist.length>500)hist.shift();
const st=$("state");st.textContent=d.imu?ST[d.s]:"IMU 未検出（配線の確認が必要）";st.className=d.s==1?"run":(d.s==2||d.s==4||!d.imu)?"bad":"";
$("bat").textContent=d.b.toFixed(2);$("ang").textContent=d.a.toFixed(1);$("dist").textContent=(d.d||0).toFixed(2);}
function onmsg(e){const d=JSON.parse(e.data);if(d.params){lim=d.limits||lim;showParams(d.params);return;}
if(d.ack){if(d.ok){msg(d.ack=="mode"?"切り替えました。次に立てたときから効きます":"変更済み");if(d.ack=="mode")showMode(+document.querySelector("input[name=mode]:checked").value);}else msg(d.why=="running"?"立っている間は切り替えられません。［停止］を押してから選んでください":"受け付けませんでした（範囲外）",true);return;}
if(d.sim){$("simbar").hidden=false;document.title="倒立振子の調整（シミュレーション）";document.querySelector("h1").textContent="倒立振子の調整（シミュレーション）";return;}
if("saved" in d){if(d.saved)msg("保存しました（電源を切っても残ります）");else msg("立っている間は保存できません。［停止］を押してから保存してください",true);return;}if("t" in d)telemetry(d);}
function connect(){ws=new WebSocket(`ws://${location.host}/ws`);ws.onmessage=onmsg;
ws.onclose=()=>{$("state").textContent="未接続（再接続中…）";$("state").className="bad";setTimeout(connect,1000);};}
$("stop").onclick=()=>{send({cmd:"stop"});msg("停止");};
$("start").onclick=()=>{send({cmd:"start"});msg("機体を立てると開始");};
$("save").onclick=()=>send({cmd:"save"});
$("defaults").onclick=()=>{if(confirm("安定する初期値に戻しますか？ゲイン・傾きの基準・左右の反転がすべて変わります。制御のしかたはそのままです。保存した値は［保存］を押すまで残ります。"))send({cmd:"defaults"});};
document.addEventListener("keydown",e=>{if(e.code=="Space"&&e.target.tagName!="INPUT"){e.preventDefault();$("stop").click();}});
function draw(){const c=$("cv"),x=c.getContext("2d"),W=c.width,H=c.height;x.clearRect(0,0,W,H);
x.strokeStyle="#eee";x.fillStyle="#888";x.font="12px sans-serif";
for(const v of [-20,-10,0,10,20]){const y=H/2-v/20*(H/2-10);x.beginPath();x.moveTo(40,y);x.lineTo(W-40,y);x.stroke();x.fillText(v,8,y+4);x.fillText(v*5,W-34,y+4);}
const line=(f,col)=>{x.strokeStyle=col;x.lineWidth=2;x.beginPath();hist.forEach((d,i)=>{const px=40+(W-80)*i/499,py=H/2-f(d)/20*(H/2-10);i?x.lineTo(px,py):x.moveTo(px,py);});x.stroke();};
line(d=>d.g,"#999");line(d=>d.u*100/5,"#d9822b");line(d=>d.a,"#1f6fb2");requestAnimationFrame(draw);}
draw();
if(demo){lim={kp:[0,1],ki:[0,10],kd:[0,.1],vkp:[0,50],vki:[0,50],offset:[-10,10],deadband:[0,.5],alpha:[.8,.999],mode:[0,1],lq_ang:[0,2],lq_rate:[0,.1],lq_pos:[0,50],lq_vel:[0,50],turn_kp:[0,.01],lq_int:[0,10],kf:[0,8]};
showParams({mode:location.search.includes("lqr")?1:0,lq_ang:.35797,lq_rate:.013238,lq_pos:6.3727,lq_vel:7.8773,turn_kp:0,lq_int:2,kf:6,kp:.18,ki:.3,kd:.005,vkp:16,vki:12,offset:5.79,deadband:.06,alpha:.98,imu_flip:0,motor_flip_l:0,motor_flip_r:1,enc_flip_l:1,enc_flip_r:0});
let t=0;setInterval(()=>{t+=.02;const a=3*Math.sin(t*2)+Math.sin(t*9);telemetry({t,aa:a,a,g:-.5*Math.sin(t),u:.06*a,v:0,b:3.92,s:1,imu:1});},20);}
else connect();
</script></body></html>)HTML";
