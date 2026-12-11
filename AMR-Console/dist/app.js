'use strict';
const $=id=>document.getElementById(id);
const marks={dashboard:'M3 3h8v8H3z M15 3h6v5h-6z M3 15h8v6H3z M15 12h6v9h-6z',history:'M3 11a9 9 0 1 1 2 7 M3 4v7h7 M12 7v6l4 2',book:'M3 4q5-2 9 1 4-3 9-1v15q-5-2-9 1-4-3-9-1z M12 5v15',chip:'M6 6h12v12H6z M9 2v4m6-4v4M9 18v4m6-4v4M2 9h4m-4 6h4m12-6h4m-4 6h4',layers:'m2 8 10-5 10 5-10 5z M3 12l9 5 9-5 M3 16l9 5 9-5',download:'M12 3v12m-5-5 5 5 5-5 M4 16v5h16v-5',activity:'M2 13h5l3-8 4 14 3-7h5',out:'M4 18 19 5 M9 5h10v10',back:'M20 6 5 19 M5 9v10h10',grid:'M3 3h18v18H3z M9 3v18m6-18v18M3 9h18M3 15h18',expand:'M3 9V3h6m6 0h6v6M3 15v6h6m6 0h6v-6',sliders:'M3 7h7m4 0h7 M3 17h11m4 0h3 M10 4v6 M14 14v6',play:'m7 4 13 8-13 8z',bluetooth:'M8 6l10 11-6 5V2l6 5L8 18',terminal:'M3 4h18v16H3z M6 8l3 3-3 3m6 1h5'};
document.querySelectorAll('[data-icon]').forEach(el=>el.innerHTML='<svg aria-hidden="true" viewBox="0 0 24 24"><path d="'+marks[el.dataset.icon]+'"/></svg>');
const coordIds=['sx','sy','gx','gy'];
coordIds.forEach((id,i)=>{for(let n=0;n<5;n++)$(id).add(new Option(n,n));$(id).value=[0,1,2,3][i];$(id).onchange=render;});
const coords=()=>coordIds.map(k=>Number($(k).value));
const cell=(x,y)=>5*y+x, xy=c=>[c%5,Math.floor(c/5)], fmt=c=>'('+xy(c).join(', ')+')';
const wall=new Int8Array(121);
for(let k=1;k<10;k+=2){wall[k]=wall[110+k]=wall[k*11]=wall[k*11+10]=4;}
for(const [x,y] of [[2,9],[5,8],[7,8],[4,7],[4,5],[6,7],[8,5],[5,4],[7,4],[2,5],[2,3],[3,2],[7,2],[8,1]])wall[y*11+x]=4;
const empty=()=>({id:0,state:0,cell:null,next:null,returning:false,out:0,back:0,grid:new Int8Array(121),trail:[],fault:0,ends:null});
let mode='demo',run=empty(),phase='offline',device,character,version=0,buffer=new Uint8Array(),timer,step=0,path=[],pending=0,lastSeen=0,bootTime=0,stale=false,joining=false,bootSeq,realCache=null;
const stateNames=['待启动','扫描中','行驶中','已完成','故障停车'];
let historyList=[];try{const h=JSON.parse(localStorage.getItem('mazelab-history')||'[]');if(Array.isArray(h))historyList=h.filter(r=>r&&typeof r==='object').slice(0,100);}catch{}
const logs=[];
function note(text){$('notice').textContent=text;}
function log(msg){logs.unshift({time:new Date().toLocaleTimeString('zh-CN',{hour12:false}),msg,mode});if(logs.length>100)logs.pop();showLogs();}
function showLogs(){const node=$('events');node.replaceChildren();for(const entry of logs.filter(x=>x.mode===mode)){const line=document.createElement('div'),time=document.createElement('time');line.className='eventLine';time.textContent=entry.time;line.append(time,document.createTextNode(entry.msg));node.append(line);}if(!node.firstChild)node.textContent='暂无运行日志';}
const faultNames={1:'控制周期异常',2:'编码器增量异常',3:'IMU 数据异常',4:'等待路径超时',5:'运动任务超时',6:'车轮堵转保护',7:'轮速方向与指令持续相反',8:'终点调整次数超限',9:'换向滑行减速不足或超时',13:'运动段中断',101:'电机输出任务停止',102:'电机任务冲突',103:'规划失败',104:'控制器准备失败',105:'目标被拒绝',110:'雷达未就绪',111:'雷达扫描超时',112:'整圈有效测距不足',113:'前向有效测距不足',114:'前方障碍距离低于 205 mm'};
function faultText(){
 const code=run.controlFault;
 return '故障码 '+run.fault+(code?' · 控制器 '+code+' '+(faultNames[code]||'未分类'):'');
}
function matchesDetail(mazeFault,detail){return mazeFault===12 ? detail>=110&&detail<=114 : mazeFault===13&&detail>0&&detail<110;}
function captureControl(v){
 if(!run.id||pending||!(active()||(run.state===4&&(run.fault===13||run.fault===12)))||
    !run.synced||v.getUint32(0,true)!==1||v.getUint32(8,true)!==version||
    v.getUint32(12,true)!==bootSeq)return;
 const fault=v.getUint32(28,true);
 if(run.state===4 && (!matchesDetail(run.fault,fault)||run.controlFault))return;
 const fields=['seq','epoch','state','fault','dt_us','imu_age_us','left_delta','right_delta',
               'left_mmps','right_mmps','target_left_mmps','target_right_mmps',
               'pwm_left_permille','pwm_right_permille','x_mm','y_mm','theta_mrad','goal_x_mm','goal_y_mm'];
 const sample={at:Date.now()};
 fields.forEach((key,i)=>sample[key]=i<6?v.getUint32(16+4*i,true):v.getInt32(16+4*i,true));
 const trace=run.controlTrace||(run.controlTrace=[]);
 trace.push(sample);if(trace.length>40)trace.shift();
 if(run.state===4){run.controlFault=fault;record();log(faultText());render();}
}
function snapshot(){
 return {id:run.id,mode,date:new Date().toISOString(),state:run.state,fault:run.fault,coords:run.ends,out_ms:run.out,back_ms:run.back,trail:[...run.trail],trail_breaks:[...(run.breaks||[])],grid:Array.from(run.grid),...(mode==='real'?{last_maze_at:lastSeen,board:identity,boot_seq:bootSeq,build_id:run.build,telemetry:active()?(stale?'interrupted':'live'):'final',control_fault:run.controlFault||null,control_samples:(run.controlTrace||[]).slice()}: {})};
}
function record(){
 const rec=snapshot();
 historyList=[rec,...historyList.filter(r=>r.id!==rec.id||r.mode!==mode)].slice(0,100);
 try{localStorage.setItem('mazelab-history',JSON.stringify(historyList));}catch{note('浏览器存储不可用，本次记录可通过导出保存。');}showRecords();
}
function showRecords(){const list=$('records');list.replaceChildren();if(!historyList.length){list.textContent='完成一次任务后，记录会显示在这里。';return;}
 for(const r of historyList){const line=document.createElement('div');line.className='record';const ends=Array.isArray(r.coords)?'('+r.coords.slice(0,2).join(',')+') → ('+r.coords.slice(2).join(',')+')':'坐标未记录';
 for(const text of [r.mode==='demo'?'模拟演示':'实车',ends,r.telemetry==='interrupted'?'遥测中断 · 结果未知':stateNames[r.state]||'未知','去程 '+(r.out_ms/1000).toFixed(2)+' s','返程 '+(r.back_ms/1000).toFixed(2)+' s',new Date(r.date).toLocaleString('zh-CN')]){const el=document.createElement('span');el.textContent=text;line.append(el);}list.append(line);}}
const active=()=>run.state===1||run.state===2;
function render(){
 const real=mode==='real',busy=active()||!!pending,locked=busy||joining;
 $('modeTag').textContent=real?'实车模式':'模拟演示';$('demoMode').classList.toggle('selected',!real);$('realMode').classList.toggle('selected',real);
 $('demoMode').disabled=real&&(busy||joining);$('realMode').disabled=!real&&busy;
 coordIds.forEach(id=>$(id).disabled=locked);
 $('status').textContent=stale?'遥测中断':pending?'等待确认':(stateNames[run.state]||'待启动');
 $('stage').textContent=stale?(run.cell===null?'等待车端状态':'最后上报 '+fmt(run.cell)+' · 当前状态未知'):pending?'已发送启动帧':run.state===0?'准备去程导航':run.state===4?faultText():run.state===3?'往返任务结束':run.returning?'正在自主返程':'正在前往终点';
 for(const key of ['out','back']){const done=key==='out'?run.returning||run.state===3:run.state===3;
 $(key).innerHTML=run[key]||done?(run[key]/1000).toFixed(2)+' <em>s</em>':'—';}
 let count=0;for(let y=1;y<11;y+=2)for(let x=1;x<11;x+=2)if(run.grid[y*11+x]<=-2)count++;
 $('count').innerHTML=count+' <em>/ 25</em>';
 $('start').disabled=busy||joining||(real&&(phase!=='ready'||stale));
 $('start').lastElementChild.textContent=real&&stale?'等待车端状态':pending?'等待车端确认':active()?'任务运行中':real?'启动车端任务':'启动演示';
 $('connect').textContent=phase==='offline'?'连接':joining?'连接中':'断开';$('connect').disabled=joining||(!real&&busy);
 $('deviceName').textContent=device?.gatt?.connected?(device.name||'蓝牙设备'):'蓝牙设备';
 $('deviceState').textContent=({ready:'固件已验证',offline:'未连接',waiting:'等待固件 BOOT',invalid:'固件版本不符',connecting:'正在连接'})[phase];
 $('mapType').textContent=!real&&!run.id?'公布迷宫 · 参考布局':real?(stale?'最后收到的车端地图':'车端占据栅格'):'演示占据栅格';drawMap();
}
function drawMap(){
 const [sx,sy,gx,gy]=run.ends||coords(),home=cell(sx,sy),goal=cell(gx,gy);
 const ref=mode==='demo'&&!run.id;const grid=ref?wall:run.grid;
 const X=g=>130+g*52,Y=g=>302-g*52;
 const pos=c=>{let [x,y]=xy(c);return [X(x+.5),Y(y+.5)];};
 let a='<defs><pattern id="unknown" width="7" height="7" patternUnits="userSpaceOnUse"><path d="m0 7 7-7" stroke="#9fb7a6" opacity=".055"/></pattern></defs>';
 a+='<rect x="130" y="42" width="260" height="260" rx="1" fill="#274040" stroke="#66807a" stroke-dasharray="3 4"/>';
 for(let i=0;i<5;i++){
 a+='<g fill="#a0b8af" font-family="monospace" font-size="11" text-anchor="middle"><text x="'+X(i+.5)+'" y="320">'+i+'</text><text x="116" y="'+(Y(i+.5)+4)+'">'+i+'</text></g>';
 for(let j=0;j<5;j++){const seen=grid[(2*j+1)*11+2*i+1]<=-2;
 a+='<rect x="'+X(i)+'" y="'+Y(j+1)+'" width="52" height="52" fill="'+(seen?'#36574c':'url(#unknown)')+'" stroke="#496261" stroke-width=".65" stroke-dasharray="3 3"/>';}}
 for(let y=0;y<11;y++)for(let x=0;x<11;x++)if((x+y)%2&&grid[y*11+x]>=2){
 const horizontal=x%2===1, x1=X((x-(horizontal?1:0))/2),yy=Y((y-(horizontal?0:1))/2);
 a+='<path d="M'+x1+' '+(yy+2)+(horizontal?'h52':'v-52')+'" stroke="#0d2224" stroke-width="6"/><path d="M'+x1+' '+yy+(horizontal?'h52':'v-52')+'" stroke="#b7cfc4" stroke-linecap="square" stroke-width="3.3"/>';}
 if(run.trail.length>1)a+='<path d="'+run.trail.map((c,i)=>(i===0||run.breaks?.includes(i)?'M':'L')+pos(c).join(' ')).join(' ')+'" fill="none" stroke="#69cbb4" stroke-width="2.8" stroke-linejoin="round" stroke-dasharray="4 4"/>';
 const marker=(c,t,color)=>{const [x,y]=pos(c);return '<g transform="translate('+x+' '+y+')"><rect x="-20" y="-20" width="40" height="40" rx="7" fill="'+color+'" fill-opacity=".14" stroke="'+color+'" stroke-dasharray="3 3"/><text y="5" fill="'+color+'" text-anchor="middle" font-family="monospace" font-weight="bold" font-size="16">'+t+'</text></g>';};
 if(run.ends||!run.id||mode==='demo'){a+=marker(home,'S','#c7f784');a+=marker(goal,home===goal?'S/G':'G','#ffc477');}
 if(run.cell!==null){const [x,y]=pos(run.cell);a+='<g transform="translate('+x+' '+y+')"><circle r="16" fill="#67cebf" opacity=".2"/><rect x="-9" y="-10" width="18" height="20" rx="5" stroke="#b5fff1" stroke-width="1.7" fill="#228b7d"/><path d="M-5-2h10" stroke="#c1fff2" stroke-width="3"/></g>';}
 $('map').innerHTML=a;
}
function newId(){return crypto.getRandomValues(new Uint32Array(1))[0]||1;}
function visit(c){if(run.trail.at(-1)!==c)run.trail.push(c);run.cell=c;}
function route(a,b){
 const queue=[a],prev=new Map([[a,null]]);
 for(const c of queue){if(c===b)break;const [x,y]=xy(c);
 for(const [dx,dy] of [[0,1],[1,0],[0,-1],[-1,0]]){const nx=x+dx,ny=y+dy,n=cell(nx,ny);
 if(nx<0||nx>4||ny<0||ny>4||wall[(2*y+1+dy)*11+2*x+1+dx]||prev.has(n))continue;prev.set(n,c);queue.push(n);}}
 const result=[];for(let c=b;c!==null;c=prev.get(c))result.unshift(c);return result;
}
function observe(c){const [x,y]=xy(c),i=(2*y+1)*11+2*x+1;run.grid[i]=-4;
 for(const offset of [1,-1,11,-11])run.grid[i+offset]=wall[i+offset]||-4;}
function demo(){
 const ends=coords(),a=cell(...ends.slice(0,2)),b=cell(...ends.slice(2));
 const forward=route(a,b);path=forward.concat([...forward].reverse().slice(1));step=0;
 run={...empty(),ends,id:newId(),state:1};visit(a);observe(a);log('演示开始，已初始化未知地图。');render();
 const started=performance.now();let returnedAt=started;
 timer=setInterval(()=>{if(step+1<path.length){run.state=2;visit(path[++step]);observe(run.cell);log('已抵达 '+fmt(run.cell));}
 if(step===forward.length-1&&!run.returning){returnedAt=performance.now();run.out=Math.round(returnedAt-started);run.returning=true;log('已到终点，开始返程。');}
 if(step===path.length-1){clearInterval(timer);run.state=3;run.back=Math.round(performance.now()-returnedAt);record();log('演示往返完成。');}render();},670);
}
function changeMode(next){if(next===mode)return;if(active()||pending||joining)return;
 if(mode==='real')realCache=run;mode=next;run=next==='real'&&realCache?realCache:empty();stale=false;note('');showLogs();render();}
$('realMode').onclick=()=>changeMode('real');$('demoMode').onclick=()=>changeMode('demo');
function crc(bytes){let c=0xffff;for(const b of bytes){c^=b<<8;for(let k=0;k<8;k++)c=((c&0x8000)?(c<<1)^0x1021:c<<1)&65535;}return c;}
function packet(id,ends){const bytes=new Uint8Array(24),v=new DataView(bytes.buffer);
 bytes.set([165,90,1,135,8,0]);v.setUint32(14,id,true);bytes.set(ends,18);v.setUint16(22,crc(bytes.subarray(2,22)),true);return bytes;}
function receive(bytes){
 const merged=new Uint8Array(buffer.length+bytes.length);merged.set(buffer);merged.set(bytes,buffer.length);buffer=merged;
 let p=0;while(p+6<=buffer.length){
 if(buffer[p]!==165||buffer[p+1]!==90||buffer[p+2]!==1){p++;continue;}
 const len=buffer[p+4]+256*buffer[p+5],end=p+16+len;
 if(len>768){p++;continue;}if(end>buffer.length)break;
 if(crc(buffer.subarray(p+2,end-2))!==buffer[end-2]+256*buffer[end-1]){p++;continue;}
 onFrame(buffer[p+3],buffer.slice(p+14,end-2));p=end;
 }buffer=buffer.slice(p);
}
let readyAfter=0,lastBoard=0,pendingEnds=null,pendingSince=0,identity='',buildId=0;
let reconnectTimer=0,reconnectAttempts=0,manualDisconnect=false;
function onFrame(type,payload){
 if(mode!=='real')return;
 const v=new DataView(payload.buffer,payload.byteOffset,payload.byteLength),now=Date.now();
 if(type===5&&payload.length===48){
 const ver=v.getUint32(8,true),seq=v.getUint32(24,true);identity=Array.from(payload.slice(12,24)).join('-');
 if(bootSeq!==undefined&&(bootSeq!==seq||buildId!==v.getUint32(44,true))){if(active()){stale=true;record();}run=empty();pending=0;stale=false;log('检测到主控复位，请确认小车位置。');}
 bootSeq=seq;buildId=v.getUint32(44,true);version=ver;bootTime=now;
 if(ver!==0x30001){phase='invalid';note('固件版本不匹配，需要 0x00030001。');}
 else if(phase==='waiting'){phase='ready';readyAfter=now+1400;log('已识别 STM32F446RE 固件 0x00030001。');note('正在同步车端任务状态。');}
 render();return;
 }
 if(phase==='ready'&&type===6&&payload.length===112){captureControl(v);return;}
 if(phase!=='ready'||type!==7||payload.length!==138)return;
 const id=v.getUint32(0,true),state=payload[4],c=payload[5],n=payload[6];
 if(!id||state<1||state>4||c>=25||n>=25)return;
 lastBoard=now;
 if(pending&&id!==pending)return;
 const matched=pending===id;
 if(run.id!==id){
 let ends=matched?pendingEnds:null;
 if(!ends){try{const m=JSON.parse(sessionStorage.getItem('mazelab-job'));if(m&&m.id===id&&m.board===identity&&m.seq===bootSeq)ends=m.ends;}catch{}}
 const saved=historyList.find(r=>r.mode==='real'&&r.id===id&&r.board===identity&&r.boot_seq===bootSeq&&r.build_id===buildId);
 run={...empty(),id,ends:ends||saved?.coords||null,build:buildId,trail:saved?.trail?.slice()||[],breaks:saved?.trail_breaks?.slice()||[],controlTrace:saved?.control_samples?.slice()||[]};log(matched?'车端已确认任务，地图已重新初始化。':'已同步车端任务。');
 }
 if(matched){pending=0;pendingEnds=null;note('');}
 const changed=run.state!==state||run.cell!==c||run.returning!==!!payload[7];
 const resumed=stale;
 reconnectAttempts=0;
 if(stale){stale=false;note('');log('遥测已恢复。');}
 if((resumed||!run.synced)&&run.trail.length&&run.trail.at(-1)!==c)
  (run.breaks||(run.breaks=[])).push(run.trail.length);
 run.synced=true;
 if(state===4&&!run.controlFault){
 const last=run.controlTrace?.at(-1);
 if(last && matchesDetail(payload[8],last.fault) && now-last.at<1800)run.controlFault=last.fault;
 }
 run.state=state;run.next=n;run.returning=!!payload[7];run.fault=payload[8];run.out=v.getUint32(9,true);run.back=v.getUint32(13,true);
 run.grid=new Int8Array(payload.buffer,payload.byteOffset+17,121).slice();visit(c);lastSeen=now;
 if(changed){log((run.returning?'返程':'去程')+' · '+stateNames[state]+' · '+fmt(c)+(run.fault?' · '+faultText():''));}
 if((changed&&state>=3)||resumed)record();
 render();
}
function notifyBytes(e){
 if(e.target!==character)return;
 const d=e.target.value;receive(new Uint8Array(d.buffer,d.byteOffset,d.byteLength));
}
function scheduleReconnect(){
 if(manualDisconnect||joining||phase!=='offline'||reconnectTimer||mode!=='real'||!(active()||pending)||reconnectAttempts>=3)return;
 const wait=1000*(2**reconnectAttempts);
 reconnectTimer=setTimeout(()=>{reconnectTimer=0;connect(true);},wait);
}
function disconnected(e){
 if(e && (e.target!==device||device.gatt.connected))return;
 if(character)character.removeEventListener('characteristicvaluechanged',notifyBytes);
 const previous=phase;
 character=null;phase='offline';version=0;buffer=new Uint8Array();bootTime=0;
 if(mode==='real'&&previous!=='offline'){
  run.synced=false;
  if(active()||pending){stale=true;if(active())record();}
  note(active()||pending?'蓝牙已断开，车端状态未知。':'蓝牙已断开。');
  log(manualDisconnect?'已手动断开蓝牙。':'蓝牙连接中断。');
 }
 scheduleReconnect();render();
}
async function connect(retry=false){
 if(joining)return;
 clearTimeout(reconnectTimer);reconnectTimer=0;
 if(device?.gatt?.connected){if(!retry){manualDisconnect=true;device.gatt.disconnect();}return;}
 if(mode!=='real')changeMode('real');
 if(!navigator.bluetooth){note('当前浏览器无法使用 Web Bluetooth。请用桌面 Chrome 或 Edge 打开本地控制台。');return;}
 manualDisconnect=false;
 if(retry){reconnectAttempts++;log('正在重连本车蓝牙（'+reconnectAttempts+'/3）。');}else reconnectAttempts=0;
 joining=true;phase='connecting';render();note('');
 try{
 const target=retry?device:await navigator.bluetooth.requestDevice({filters:[{namePrefix:'HC-04'}],optionalServices:[0xffe0]});
 if(device&&device.id!==target.id){run=empty();pending=0;stale=false;bootSeq=undefined;lastSeen=lastBoard=0;}
 device?.removeEventListener('gattserverdisconnected',disconnected);
 device=target;device.addEventListener('gattserverdisconnected',disconnected);
 const server=await device.gatt.connect(),service=await server.getPrimaryService(0xffe0);
 character=await service.getCharacteristic(0xffe1);
 character.addEventListener('characteristicvaluechanged',notifyBytes);
 phase='waiting';bootTime=Date.now();await character.startNotifications();log('已订阅 HC-04BLE 数据。');
 }catch(e){
 if(!retry)manualDisconnect=true;
 if(device?.gatt?.connected)device.gatt.disconnect();
 disconnected();note(e.name==='NotFoundError'&&!retry?'未选择设备。':'蓝牙连接失败：'+e.message);
 }finally{joining=false;if(retry&&reconnectAttempts>=3&&phase==='offline')note('自动重连未成功，请点击「连接」恢复监测。');scheduleReconnect();render();}
}
async function start(){
 if(active()||pending||joining)return;note('');
 if(mode==='demo'){demo();return;}
 if(stale||phase!=='ready'||!character||Date.now()<readyAfter||Date.now()-bootTime>5500){note('等待新鲜的车端状态后再启动。');return;}
 pending=newId();pendingEnds=coords();pendingSince=Date.now();
 try{sessionStorage.setItem('mazelab-job',JSON.stringify({id:pending,ends:pendingEnds,board:identity,seq:bootSeq}));}catch{}
 render();
 try{const bytes=packet(pending,pendingEnds),ch=character;
 for(let offset=0;offset<bytes.length;offset+=20){
 const chunk=bytes.slice(offset,offset+20);
 if(ch.properties.writeWithoutResponse)await ch.writeValueWithoutResponse(chunk);
 else await ch.writeValueWithResponse(chunk);}
 log('已发送坐标，等待板端确认。');
 }catch(e){note('启动帧发送异常，请核对车端状态：'+e.message);}
}
setInterval(()=>{
 if(mode!=='real')return;const now=Date.now();
 if(phase==='waiting'&&now-bootTime>10000)note('已连接但未收到 BOOT 帧。检查供电、串口与固件版本。');
 if(readyAfter&&now>=readyAfter&&phase==='ready'){readyAfter=0;if(!stale&&!pending)note('');render();}
 if(phase==='ready'&&((active()&&now-lastSeen>5500)||now-bootTime>5500)){
 if(!stale){stale=true;if(active())record();note('遥测已中断，实车任务可能仍在运行。');render();}
 }else if(phase==='ready'&&!active()&&!pending&&stale&&now-bootTime<2000){stale=false;note('');render();}
 if(pending&&now-pendingSince>6500){note('尚未收到本次任务确认，请观察车辆。连接正常且车端持续报告空闲时，可重新启动。');
 if(phase==='ready'&&now-bootTime<2000&&(!lastBoard||now-lastBoard>5500||!active())&&now-pendingSince>10000){
 pending=0;pendingEnds=null;render();}}
},500);
$('start').onclick=start;$('connect').onclick=()=>connect();
$('demoMode').onclick=()=>{if(mode==='real'&&!active()&&!pending&&!joining){if(device?.gatt?.connected)device.gatt.disconnect();changeMode('demo');}};
$('clear').onclick=()=>{for(let i=logs.length-1;i>=0;i--)if(logs[i].mode===mode)logs.splice(i,1);showLogs();};
$('export').onclick=()=>{
 const blob=new Blob([JSON.stringify({generated:new Date().toISOString(),records:mode==='real'&&active()?[snapshot(),...historyList.filter(r=>r.id!==run.id||r.mode!=='real')]:historyList,events:logs},null,2)],{type:'application/json'});
 const url=URL.createObjectURL(blob),a=document.createElement('a');a.href=url;a.download='MazeLab-'+new Date().toISOString().slice(0,10)+'.json';a.click();setTimeout(()=>URL.revokeObjectURL(url),1000);note('已导出本机任务记录与本次运行日志。');};
function expand(on){document.querySelector('.mapPanel').classList.toggle('large',on);$('expand').setAttribute('aria-expanded',String(on));$('expand').title=on?'收起地图':'展开地图';$('expand').setAttribute('aria-label',$('expand').title);}
$('expand').onclick=()=>expand(!document.querySelector('.mapPanel').classList.contains('large'));
document.addEventListener('keydown',e=>{if(e.key==='Escape')expand(false);});
document.querySelectorAll('[data-page]').forEach(b=>b.onclick=()=>{for(const id of ['dashboard','history','guide'])$(id).hidden=id!==b.dataset.page;
 document.querySelectorAll('[data-page]').forEach(n=>n.classList.toggle('active',n===b));$('crumb').textContent=$('title').textContent=b.textContent;
 $('subtitle').textContent={dashboard:'配置导航任务，观察迷宫建图与自主往返进度。',history:'查看此浏览器保存的模拟与实车任务。',guide:'从连接设备到完成现场计时测试。'}[b.dataset.page];note('');showRecords();});
log('模拟环境已就绪，可配置起点与终点。');render();showRecords();
