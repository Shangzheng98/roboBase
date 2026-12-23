'use strict';
(() => {
const $ = id=>document.getElementById(id);
const {meta,cases} = JSON.parse($('dataset').textContent);
$('dataset').remove();
const keys=['classic','modern'], colors=['#ffb466','#5fe0c0'], ref='#79acff', grid='#273240';
const tau=Math.PI*2, q=Math.PI/2;
const fmt=(n,d=2)=>n==null?'—':n.toFixed(d);
const num=(n,d=2)=>String(n).padStart(d,'0');
const sec=i=>i/meta.fps;
const faceAt=p=>(4-Math.round(p[2]/q)%4)%4;
const projected=([x,y])=>[320+3*x,186+1.5*y];
const visible=p=>Array.from('ABCD').filter((_,i)=>p[3]&(1<<i)).join('')||'—';
const on=id=>$(id).getAttribute('aria-pressed')==='true';
const press=(id,state)=>$(id).setAttribute('aria-pressed',String(state));
let clip, frame, photo, index=-1, requested=0, token=0, running=false, dimension=0;
let animation, previousTime, pending=false, changes=[];
const canvases=[$('oldView'),$('newView')];

function line(c,a,b,ink,width=1,dash=[]){
  c.beginPath();c.strokeStyle=ink;c.lineWidth=width;c.setLineDash(dash);
  c.moveTo(...a);c.lineTo(...b);c.stroke();c.setLineDash([]);
}
function dot(c,[x,y],r,ink,hollow=false){
  c.beginPath();c.arc(x,y,r,0,tau);
  if(hollow){c.strokeStyle=ink;c.lineWidth=1.6;c.stroke()}
  else {c.fillStyle=ink;c.fill()}
}
function type(c,text,x,y,ink,size=12,align='left',bold=false){
  c.fillStyle=ink;c.textAlign=align;c.textBaseline='middle';
  c.font=(bold?'600 ':'')+size+'px "Noto Sans CJK SC",sans-serif';
  c.fillText(text,x,y);
}
function label(c,text,x,y,ink){
  c.font='600 13px monospace';
  const w=c.measureText(text).width+12;
  x=Math.max(3,Math.min(636-w,x));y=Math.max(2,Math.min(358,y));
  c.fillStyle='#08121cf0';c.fillRect(x,y,w,22);c.fillStyle=ink;
  c.textAlign='left';c.textBaseline='middle';c.fillText(text,x+6,y+11);
}
function shape(c,points,ink){
  if(!points.length)return;
  c.beginPath();c.moveTo(...points[0]);
  for(const p of points.slice(1))c.lineTo(...p);
  c.closePath();c.fillStyle=ink+'22';c.fill();c.strokeStyle=ink;c.lineWidth=1.7;c.stroke();
  for(const p of points){dot(c,p,4,'#0b1218');dot(c,p,2.6,ink)}
}
function camera(c,lane){
  const ink=colors[lane];
  c.drawImage(photo,0,0,640,384);
  if(!lane){
    if(on('roi')){
      c.strokeStyle=ink;c.lineWidth=1;c.setLineDash([6,5]);c.strokeRect(...frame.roi);c.setLineDash([]);
    }
    shape(c,frame.old,ink);
  } else {
    if(on('boxes'))for(const [x,y,w,h,s] of frame.boxes){
      c.strokeStyle=ink;c.lineWidth=1;c.setLineDash([5,4]);c.strokeRect(x,y,w,h);c.setLineDash([]);
      label(c,fmt(100*s,1)+'%',x,y-23,ink);
    }
    for(const fit of frame.fits)for(const pts of fit[4])shape(c,pts,ink);
  }
  if(on('truth'))frame.truth.forEach((p,k)=>{
    const center=projected(p);
    dot(c,center,8,ref,true);
    if(k||frame.truth.length>1)label(c,'R'+(k+1),center[0]-14,center[1]-43,ref);
  });
  for(const [id,x,y,,observed] of frame[keys[lane]]){
    const p=projected([x,y]);
    dot(c,p,4,ink,!observed);
    label(c,'T'+id+(observed?'':' ~'),p[0]+11,p[1]-20,ink);
  }
  if(!frame[keys[lane]].length)label(c,'NO POSE',14,345,'#bec9d6');
}
function surface(el){
  const w=el.clientWidth,h=el.clientHeight,r=Math.min(2,devicePixelRatio||1);
  if(el.width!==Math.round(w*r)||el.height!==Math.round(h*r)){
    el.width=Math.round(w*r);el.height=Math.round(h*r);
  }
  const c=el.getContext('2d');c.setTransform(r,0,0,r,0,0);
  c.clearRect(0,0,w,h);return [c,w,h];
}
function map(c,w,h){
  const multi=frame.truth.length>1,scale=Math.min((w-36)/203,(h-12)/(multi?160:112));
  const at=(x,y)=>[w/2+x*scale,h/2+y*scale];
  for(let k=-180;k<=180;k+=20){
    const [x,y]=at(k,k);
    if(x>=12&&x<=w-12)line(c,[x,3],[x,h-6],grid);
    if(y>=3&&y<=h-6)line(c,[12,y],[w-12,y],grid);
  }
  const truth=on('truth');
  // Connect consecutive observations only; gaps stay empty in the classic trace.
  for(const key of ['truth',...keys]){
    const actual=key==='truth';
    if(actual&&!truth)continue;
    const ink=actual?ref:colors[keys.indexOf(key)];
    let last=new Map();
    for(let i=0;i<=index;i++){
      const next=new Map();
      clip.frames[i][key].forEach((p,j)=>{
        const id=actual?j:p[0],xy=actual?at(p[0],p[1]):at(p[1],p[2]);
        const observed=actual||p[4];
        if(last.has(id))line(c,last.get(id),xy,ink,actual?3:1.65,observed?[]:[2,3]);
        if(!observed)dot(c,xy,1.6,ink,true);
        next.set(id,xy);
      });
      last=next;
    }
  }
  function draw(x,y,yaw,mask,ink,observed=true){
    c.save();c.translate(...at(x,y));c.rotate(-yaw);c.scale(scale,scale);
    if(mask!=null){
      c.fillStyle=ref+'11';c.fillRect(-25,-25,50,50);c.lineWidth=1/scale;
      c.strokeStyle=ref+'70';c.strokeRect(-25,-25,50,50);
    }
    for(let i=0;i<4;i++){
      if(mask!=null){
        line(c,[-12,25],[12,25],mask&(1<<i)?ref:'#495670',4/scale);
        if(!multi){
          c.save();c.translate(0,16);c.rotate(yaw+i*q);c.scale(1/scale,1/scale);
          type(c,'ABCD'[i],0,0,mask&(1<<i)?'#c8e1ff':'#95a7bf',11,'center');c.restore();
        }
      }else{
        line(c,[-11,27],[11,27],ink,1.8/scale,observed?[]:[2,2]);
      }
      c.rotate(-q);
    }
    c.restore();
    dot(c,at(x,y),mask!=null?6:3,ink,!observed||mask!=null);
  }
  if(truth)frame.truth.forEach(([x,y,a,m],j)=>{
    draw(x,y,a,m,ref);
    if(multi)type(c,'R'+(j+1),...at(x,y+(j?16:-16)),'#d6e4ff',11,'center');
  });
  keys.forEach((key,k)=>frame[key].forEach(([,x,y,yaw,seen])=>draw(x,y,yaw,null,colors[k],seen)));
  type(c,'20 cm',15,h-24,'#abc0d9',11);line(c,[15,h-13],[15+20*scale,h-13],'#abc0d9',1.7);
}
function plot(c,w,h){
  const left=38,right=w-17,top=28,bottom=h-30;
  const rows=keys.map(k=>clip.scores[k].series),n=clip.frames.length;
  const max=Math.max(0,...rows.flatMap(s=>s.map(r=>r[dimension]||0)));
  const range=Math.max(1,Math.ceil(max/(dimension?5:2))*(dimension?5:2));
  const x=i=>left+(right-left)*i/(n-1), y=v=>bottom-(bottom-top)*v/range;
  for(let j=0;j<=4;j++){
    const v=range*j/4,yy=y(v);
    line(c,[left,yy],[right,yy],grid);
    type(c,String(+v.toFixed(2)),left-7,yy,'#99aabd',11,'right');
    const t=Math.round((n-1)*j/4);
    type(c,'#'+t,x(t),bottom+16,'#99aabd',11,'center');
  }
  if(on('truth'))for(const i of changes)line(c,[x(i),top],[x(i),bottom],'#354251',.9,[3,5]);
  for(const [k,series] of rows.entries()){
    const ink=colors[k];
    let last=null;
    series.forEach((r,i)=>{
      const v=r[dimension];
      if(v===null){last=null;return}
      const p=[x(i),y(v)],ids=r[3];
      const interp=clip.frames[i][keys[k]].some(t=>!t[4]&&ids.includes(t[0]));
      if(last)line(c,last,p,ink,1.65,interp?[2,3]:[]);
      dot(c,p,interp?2.1:1.25,ink,interp);last=p;
    });
    const current=series[index][dimension];
    type(c,(k?'4.0  ':'2020  ')+fmt(current)+(current==null?'':dimension?'°':' cm'),
         k?right:left,10,ink,12,k?'right':'left',true);
  }
  line(c,[x(index),top-4],[x(index),bottom+3],'#bfcfe3',1);
  rows.forEach((s,k)=>{
    const curr=s[index][dimension];
    if(curr!==null)dot(c,[x(index),y(curr)],4,colors[k]);
  });
}
function graphs(){
  if(!frame)return;
  map(...surface($('map')));plot(...surface($('plot')));
}
function display(){
  if(!frame)return;
  const f=frame;
  canvases.forEach((el,k)=>camera(el.getContext('2d'),k));
  $('oldStatus').textContent=f.old.length?'单板 · T'+(f.classic[0]?.[0]??'—'):'未检出';
  const measured=f.fits.reduce((a,v)=>a+v[4].length,0);
  const interpolated=f.modern.filter(t=>!t[4]).length;
  $('newStatus').textContent=measured||interpolated?measured+' 面'+(interpolated?' · 插值 '+interpolated:' · '+f.modern.length+' 车'):'无位姿';
  $('time').textContent='#'+num(index,3)+'  /  '+fmt(sec(index))+' s';
  $('seek').value=index;
  $('face').textContent=on('truth')?'可见  '+f.truth.map((p,j)=>'R'+(j+1)+' '+visible(p)).join(' · '):'20 cm / 格';
  $('screens').dataset.frame=index;
  $('screens').dataset.scene=clip.id;
  $('prev').disabled=index===0;$('next').disabled=index===clip.frames.length-1;
  $('jump').disabled=!changes.length;
  graphs();
}
function load(i){
  const n=++token;
  pending=true;
  requested=Math.max(0,Math.min(clip.frames.length-1,i));
  const candidate=clip.frames[requested],img=new Image();
  img.onload=()=>{
    if(n!==token)return;
    pending=false;index=requested;photo=img;frame=candidate;display();
  };
  img.onerror=()=>{
    if(n!==token)return;
    pending=false;stop();$('error').hidden=false;$('error').textContent='预览帧读取失败';
  };
  img.src='data:image/jpeg;base64,'+candidate.jpg;
}
function stop(){
  cancelAnimationFrame(animation);running=false;
  $('play').setAttribute('aria-label','播放');
  $('play').querySelector('use').setAttribute('href','#start');
}
function pauseAt(i){stop();load(i)}
function play(){
  if(running){stop();return}
  if(index>=clip.frames.length-1)load(0);
  running=true;$('play').setAttribute('aria-label','暂停');
  $('play').querySelector('use').setAttribute('href','#pause');
  previousTime=performance.now();
  function tick(now){
    if(!running)return;
    const duration=1000/meta.fps/Number($('speed').value);
    if(now-previousTime>=duration&&!pending){
      previousTime=Math.max(now-duration,previousTime+duration);
      load((index+1)%clip.frames.length);
    }
    animation=requestAnimationFrame(tick);
  }
  animation=requestAnimationFrame(tick);
}
function stats(){
  const metrics=[
    ['算法',(_,i)=>i?'4.0 整车':'2020 单板'],
    ['车心误差',s=>fmt(s.cm)+(s.cm==null?'':' cm')],
    ['朝向误差',s=>fmt(s.deg)+(s.deg==null?'':'°')],
    ['直接观测率',s=>fmt(s.seen*100,1)+'%'],
    ['覆盖率',s=>fmt(s.coverage*100,1)+'%'],
    ['ID 切换',s=>s.switches+' 次'],
    clip.id==='reverse'?['换向恢复',s=>s.recovery!=null?s.recovery+' ms':'—']:['未匹配估计',s=>s.extra+' 次']
  ];
  $('stats').replaceChildren();
  for(const [title,value] of metrics){
    const div=document.createElement('div');div.className='stat'+(title==='算法'?' first':'');
    const name=document.createElement('span');name.textContent=title;div.append(name);
    keys.forEach((key,k)=>{
      const v=document.createElement('strong');v.className=key;v.textContent=value(clip.scores[key],k);
      div.append(v);
    });
    $('stats').append(div);
  }
  $('observations').textContent=clip.frames.length+' 帧 · '+clip.frames[0].truth.length+' 台车 · 误差仅统计匹配成功的车次';
  const notes={
    travel:'车心沿弧形路线平移。点「下次换面」可以逐次查看最正对相机的装甲板切换。',
    spin:'车心保持静止。俯视图中估计车心偏离蓝色圆环的幅度反映了位置抖动。',
    reverse:meta.rpm?'车体在第 48 帧反向旋转。恢复需连续 3 帧达到位置与角度门限。':'转速为零，此次没有反转事件。',
    cover:'两次前景遮挡。4.0 只对不超过 12 帧且有两端观测的同一轨迹空缺做离线插值。',
    cross:'R1 和 R2 在两条不同的车道上交会。俯视图按仿真编号标记，画面中的 T 编号由算法独立分配。',
    light:'亮度最低为原图的 25%，叠加最宽 19 像素的水平模糊。未匹配的帧保留空白。'
  };
  $('note').textContent=notes[clip.id]+' 本报告基于已知几何的正交投影合成场景，仅用于离线分析。';
}
function select(j){
  stop();clip=cases[j];frame=null;index=-1;changes=[];
  const fs=clip.frames;
  for(let i=1;i<fs.length;i++){
    if(fs[i].truth.some((p,k)=>faceAt(p)!==faceAt(fs[i-1].truth[k])))changes.push(i);
  }
  Array.from($('scenes').children).forEach((button,k)=>button.setAttribute('aria-pressed',String(k===j)));
  $('spec').textContent=(clip.id==='cross'?meta.rpm+' / '+fmt(meta.rpm*.72,1):meta.rpm)+' RPM  ·  '+(clip.id==='spin'?0:meta.travel)+' cm 横移  ·  '+meta.fps+' FPS  ·  640 × 384';
  $('seek').max=fs.length-1;
  stats();load(0);
}
cases.forEach((s,k)=>{
  const button=document.createElement('button'),numEl=document.createElement('b');
  numEl.textContent=num(k+1);button.append(numEl,document.createTextNode(s.name));
  button.addEventListener('click',()=>select(k));$('scenes').append(button);
});
$('play').onclick=play;
for(const el of canvases)el.onclick=play;
$('prev').onclick=()=>pauseAt(requested-1);
$('next').onclick=()=>pauseAt(requested+1);
$('seek').oninput=e=>pauseAt(+e.target.value);
$('jump').onclick=()=>{if(changes.length)pauseAt(changes.find(i=>i>requested)??changes[0])};
$('plot').onclick=e=>{
  const rect=$('plot').getBoundingClientRect();
  pauseAt(Math.round((e.clientX-rect.left-38)/(rect.width-55)*(clip.frames.length-1)));
};
['dist','yaw'].forEach((id,k)=>$(id).onclick=()=>{
  dimension=k;press('dist',k===0);press('yaw',k===1);graphs();
});
for(const id of ['roi','boxes','truth'])$(id).onclick=()=>{press(id,!on(id));display()};
new ResizeObserver(graphs).observe($('plot'));
window.addEventListener('resize',graphs);
document.addEventListener('keydown',e=>{
  if($('modal').open||e.metaKey||e.altKey||e.ctrlKey||['INPUT','SELECT'].includes(e.target.tagName))return;
  if(e.code==='Space'&&e.target.tagName!=='BUTTON'){e.preventDefault();play()}
  if(e.code==='ArrowRight')pauseAt(requested+1);
  if(e.code==='ArrowLeft')pauseAt(requested-1);
  if(e.code==='KeyF')$('jump').click();
});
document.addEventListener('visibilitychange',()=>{if(document.hidden)stop()});

function capture(){
  const image=document.createElement('canvas');image.width=1328;image.height=806;
  const c=image.getContext('2d');
  c.fillStyle='#0a0e14';c.fillRect(0,0,image.width,image.height);
  type(c,'roboBase  4.0',18,32,'#f0f5fa',24,'left',true);
  type(c,'VT ROBOGRINDER   /   离线仿真',212,33,'#9dacc0',14);
  type(c,clip.name+'    /    #'+num(index,3)+'    '+fmt(sec(index))+' s    /    '+meta.fps+' FPS',1309,32,'#d7dfeb',16,'right');
  canvases.forEach((el,k)=>{
    const x=16+656*k;
    c.fillStyle='#121922';c.fillRect(x,64,640,424);
    type(c,k?'4.0   整车拟合   /   PanelNet':'2020   经典视觉   /   OpenCV',x+14,84,colors[k],17,'left',true);
    type(c,$(k?'newStatus':'oldStatus').textContent,x+624,84,colors[k],15,'right');
    c.drawImage(el,x,104);
  });
  [[map,16,536,'俯视轨迹'],[plot,568,744,dimension?'朝向误差   /   °':'车心误差   /   cm']].forEach(([fn,x,w,title])=>{
    c.fillStyle='#121922';c.fillRect(x,504,w,248);
    type(c,title,x+16,526,'#e5ecf5',16,'left',true);
    if(fn===map)type(c,$('face').textContent,x+w-17,526,ref,14,'right');
    c.save();c.translate(x+6,548);fn(c,w-12,200);c.restore();
  });
  type(c,'●  2020',20,779,colors[0],14);type(c,'●  4.0',111,779,colors[1],14);
  if(on('truth'))type(c,'●  仿真真值',192,779,ref,14);
  type(c,'空心点为离线插值，断线为缺测',1306,779,'#a1b1c5',14,'right');
  return image;
}
function openModal(save){
  stop();$('save').hidden=!save;$('help').hidden=save;$('title').textContent=save?'导出当前场景':'读图说明';
  $('modal').showModal();
}
$('export').onclick=()=>openModal(true);
$('guide').onclick=()=>openModal(false);
$('close').onclick=()=>$('modal').close();
function download(blob,tag){
  if(!blob)return;
  const a=document.createElement('a');a.href=URL.createObjectURL(blob);a.download='roboBase4-'+clip.id+tag;
  a.click();setTimeout(()=>URL.revokeObjectURL(a.href),10000);$('modal').close();
}
$('png').onclick=()=>{
  if(!frame||pending)return;
  const suffix='-'+num(index,3)+'.png';
  capture().toBlob(blob=>download(blob,suffix),'image/png');
};
$('json').onclick=()=>{
  const slim=clip.frames.map(({jpg,...rest})=>rest);
  download(new Blob([JSON.stringify({meta,...clip,frames:slim})],{type:'application/json'}),'.json');
};
$('csv').onclick=()=>{
  const rows=[['frame','time_s','algorithm','center_cm','yaw_deg','id_switches','R1_id','R2_id','direct','interpolated']];
  clip.frames.forEach((f,i)=>keys.forEach(key=>{
    const [cm,deg,sw,ids]=clip.scores[key].series[i];
    const paired=f[key].filter(t=>ids.includes(t[0]));
    const seen=paired.filter(t=>t[4]).length;
    rows.push([i,fmt(sec(i),5),key,cm,deg,sw,ids[0],ids[1],seen,paired.length-seen]);
  }));
  download(new Blob([rows.map(r=>r.join(',')).join('\r\n')],{type:'text/csv'}),'.csv');
};
select(0);
})();
