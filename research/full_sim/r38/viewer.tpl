<!doctype html><html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>IA-Tracker · R38 闭环对照</title>
<style>
body{background:#f6f8fa;color:#132c3d;font:15px/1.55 system-ui,sans-serif;margin:3% auto;padding:0 3%;max-width:1220px;font-variant-numeric:tabular-nums}
h1{font-size:25px;margin:8px 0}small,footer{color:#4e6574}button,select{border:1px solid #bdcbd6;border-radius:5px;font:inherit;color:inherit;padding:5px 10px;background:white;cursor:pointer}
.row{display:flex;align-items:center;gap:12px;flex-wrap:wrap;margin:14px 0}input{flex:1;accent-color:#176391;min-width:120px}#scenes{display:grid;grid-template-columns:repeat(3,1fr);gap:12px}section{padding:14px;background:white;border:1px solid #dce5ed;border-radius:9px}canvas{width:100%;display:block}output{font-weight:650;min-width:6em}b{font-size:16px}em{font-style:normal;float:right;font-weight:650}
#bar{height:96px;cursor:pointer;margin:10px 0} .values{font-size:14px}footer{font-size:13px;margin-top:16px}#play{background:#135a83;color:white} @media(max-width:780px){#scenes{grid-template-columns:1fr}section canvas{max-height:250px;object-fit:contain}}
</style>
<small>IA-TRACKER　/　R38　/　GAZEBO</small><h1>三种前端的闭环轨迹与近人间隙</h1>
<div class="row"><select id="select"></select><select id="spot" aria-label="跳到关键时刻"></select><button id="jump">回到墙角</button><button id="contact" hidden>查看接触前 1 秒</button><button id="prev">前一帧</button><button id="play">播放</button><button id="next">后一帧</button><select id="speed"><option value=".25">0.25×</option><option value=".5" selected>0.5×</option><option value="1">1×</option><option value="4">4×</option></select></div>
<div id="scenes"></div>
<div class="row"><output id="time"></output><input aria-label="仿真时间" type="range" id="slider" min="0" max="3731" step="1"></div>
<canvas id="bar"></canvas>
<small>点击时间轴跳转。绿色为可见，红色为失跟，深色为接触。蓝线标出倒车，紫点为制动干预后的首个采样。</small>
<footer>车辆为蓝色矩形，橙点为目标，淡蓝扇形表示 117.5° / 5 m 观测范围。视图按车心居中，均为相同朝向和比例。轨迹尾迹为过去 2 s。车速与前轮角取自仿真接收的指令。人车间隙按车身到目标中心的距离减 0.25 m 计算。规划标记仅在对应的观测时刻显示。首拍取用表示控制器随后发布了这一拍，制动可能改写其内容。进度以 20 Hz 真值帧为准。</footer>
<script>
const data=__DATA__, el=id=>document.getElementById(id),names={F1:'F1','G3-tail':'G3-tail','G3-local':'G3-local'},keys=Object.keys(names),starts={2028:61.7,2029:53.5,2031:178.2};
let s,r,frame,playing=false,then,origin;
for(let key of keys){let p=document.createElement('section');p.innerHTML='<b>'+names[key]+'</b><em id="label'+key+'"></em><canvas width="720" height="600" id="cv'+key+'"></canvas><div class="values" id="v'+key+'"></div>';el('scenes').appendChild(p)}
for(let seed in data)for(let rep in data[seed].runs)if(keys.every(k=>data[seed].runs[rep][k]))el('select').add(new Option(seed+' · '+(rep==2?'第一轮':'第二轮'),seed+'-'+rep));
function plot(key){
 let a=r[key],t=a.trace,[x,y,yaw,v,d,ang,dist,m,gap,wall]=t[frame],q=s.target[frame],c=el('cv'+key).getContext('2d');
 c.resetTransform();c.clearRect(0,0,720,600);c.translate(360,300);c.scale(55,-55);c.translate(-x,-y);
 c.fillStyle='#d4dce2';for(const [l,b,h,u] of s.walls)c.fillRect(l,b,h-l,u-b);
 c.fillStyle='#3487c122';c.beginPath();c.moveTo(x,y);c.arc(x,y,5,yaw-1.02538,yaw+1.02538);c.fill();
 function line(pts,col,width){c.strokeStyle=col;c.lineWidth=width;c.beginPath();for(const p of pts)c.lineTo(p[0],p[1]);c.stroke()}
 let i=Math.max(0,frame-40);line(t.slice(i,frame+1),'#3183b9',.055);line(s.target.slice(i,frame+1),'#eb9738',.055);
 c.setLineDash([.14,.08]);line([[x,y],q],m&7?'#c33a37':'#0d7863',.052);c.setLineDash([]);
 c.fillStyle='#db7719';c.beginPath();c.arc(...q,.25,0,2*Math.PI);c.fill();c.save();c.translate(x,y);c.rotate(yaw);c.fillStyle='#18567d';c.fillRect(-.5,-.4,1,.8);line([[-.15,-.22],[.26,0],[-.15,.22]],'white',.07);c.restore();
 let status=[m&1?'遮挡':'',m&2?'出视场':'',m&4?'超距':'',m&8?'触墙':'',m&16?'碰到目标':''].filter(Boolean).join(' · ')||'可见';
 el('label'+key).textContent=(frame>=a.contact&&!(m&24)?'接触后 · ':'')+status;el('label'+key).style.color=(m&31)||frame>=a.contact?'#b53934':'#09765d';
 let plan=a.plan[frame],mark=plan?['复用','搜索','保留前缀','空路径'][plan[0]]+' · '+plan[1]+' 步 · 扩展 '+plan[2]+(plan[3]?' · 首拍取用':''):'';
 if(m&32)mark+=' 制动干预';
 el('v'+key).innerHTML='速度 '+v.toFixed(2)+' m/s　转角 '+(d*180/Math.PI).toFixed(1)+'°<br>偏角 '+ang.toFixed(1)+'°　距离 '+dist.toFixed(2)+' m<br>人车间隙 <strong style="color:'+(gap<.3?'#b53934':'#09765d')+'">'+gap.toFixed(3)+'</strong> m　墙余量 '+wall.toFixed(3)+' m<br>全程可见 '+a.pct.toFixed(2)+'%　失跟 '+a.lost.toFixed(2)+' s<br><span style="color:#7646ac">'+(mark||'&nbsp;')+'</span>';
}
function render(){
 el('slider').value=frame;el('time').textContent=(frame/20).toFixed(2)+' s';keys.forEach(plot);
 let b=el('bar'),w=b.width=b.clientWidth*2;b.height=192;let c=b.getContext('2d'),step=(w-146)/3732;
 keys.forEach((k,j)=>{let y=13+j*63;c.fillStyle='#21415b';c.font='24px sans-serif';c.fillText(names[k],1,y+23);
 r[k].trace.forEach((a,i)=>{let m=a[7],x=136+i*step;c.fillStyle=m&24?'#21252b':m&7?'#c84d45':'#57ab91';c.fillRect(x,y,step+1,27);if(a[3]<-.05){c.fillStyle='#226598';c.fillRect(x,y+30,step+1,5)}if(m&32){c.fillStyle='#7742ad';c.fillRect(x,y+39,3,6)}})});
 c.fillStyle='#142a3b';c.fillRect(136+frame*step,0,3,192)
}
function stop(){playing=false;el('play').textContent='播放'}
function go(f){stop();frame=Math.max(0,Math.min(3731,Math.round(f)));render()}
function change(){let [seed,rep]=el('select').value.split('-');s=data[seed];r=s.runs[rep];let hit=Math.min(...keys.map(k=>r[k].contact));
 el('contact').hidden=hit>=3732;el('contact').onclick=()=>go(hit-20);
 let spot=el('spot');spot.innerHTML='';spot.add(new Option('关键时刻',starts[seed]));
 let pts={2028:[23.65,61.55,61.95,62.15,62.35,62.75,63.25,75.95,76.55,77.15,78.35,79.2,160.95],2029:[11.15,54.6,56.90,57.25,57.55,117.35],2031:[69.35,76.95,79.3,81.15,124.55,179.1]};
 for(let t of pts[seed])spot.add(new Option(t.toFixed(2)+' s',t));
 spot.onchange=()=>go(20*spot.value);go(starts[seed]*20)}
el('select').onchange=el('jump').onclick=change;el('prev').onclick=()=>go(frame-1);el('next').onclick=()=>go(frame+1);el('slider').oninput=e=>go(+e.target.value);
el('bar').onclick=e=>go((2*e.offsetX-136)*3732/(el('bar').width-146));
function loop(now){if(!playing)return;let n=Math.min(3731,origin+Math.floor((now-then)*el('speed').value/50));if(n!=frame){frame=n;render()}if(n==3731)stop();else requestAnimationFrame(loop)}
el('play').onclick=()=>{if(playing)return stop();if(frame==3731)frame=0;playing=true;el('play').textContent='暂停';then=performance.now();origin=frame;requestAnimationFrame(loop)};
el('speed').onchange=()=>{then=performance.now();origin=frame};window.onresize=render;change();
</script></html>
