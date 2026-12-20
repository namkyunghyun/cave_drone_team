// 설명용 작은 동굴(위에서 본 2차원). 규칙과 숫자는 team1.py와 같게 줄인 것: 칸 0.5 m, +8/-3, 여유 0.75 m, 2초 계획, 당근점 4 m, 제동 3 m/s².
const W=100,H=52,S=10,id=(x,y)=>y*W+x,css=n=>getComputedStyle(document.documentElement).getPropertyValue(n).trim();
const ROCK=new Uint8Array(W*H).fill(1);
(()=>{const dig=(pts,r)=>{for(let k=0;k<pts.length-1;k++){const[a,b]=[pts[k],pts[k+1]],n=60;for(let i=0;i<=n;i++){const x=a[0]+(b[0]-a[0])*i/n,y=a[1]+(b[1]-a[1])*i/n,q=r+.7*Math.sin(x*.9)+.5*Math.cos(y*1.3);
 for(let v=0;v<H;v++)for(let u=0;u<W;u++)if((u-x)**2+(v-y)**2<q*q&&u>0&&v>0&&u<W-1&&v<H-1)ROCK[id(u,v)]=0}}};
 dig([[4,26],[24,26]],4.2);dig([[24,26],[38,13],[54,10]],3.6);dig([[54,10],[56,10]],5.5);dig([[24,26],[36,40],[56,42],[72,36],[80,24],[88,14]],4.4);dig([[88,13],[89,13]],6.5);
 ROCK[id(57,44)]=ROCK[id(58,44)]=1})();
const BASE=[6,26.5],MAN=[90,12];
class Sim{
 constructor(o={}){this.o=o;this.L=new Int8Array(W*H);this.p=[...BASE];this.v=[0,0];this.yaw=0;this.t=0;this.phase='explore';this.path=null;this.goal=null;this.next=0;this.ban=[];this.trail=[[...BASE]];this.hits=[];this.say='이륙했습니다. 아는 것이 없어서 주변부터 봅니다.';this.cl=[];this.seed=7;this.near=9;this.fwd=99;this.lim=3;this.done=0;this.back=false}
 rnd(){this.seed=(this.seed*16807)%2147483647;return this.seed/2147483647}
 ray(x,y,a,R=24){const c=Math.cos(a),s=Math.sin(a);for(let d=0;d<R;d+=.25)if(ROCK[id(Math.floor(x+c*d),Math.floor(y+s*d))])return d;return R}
 scan(){const free=new Set,hit=new Set;this.hits=[];this.near=99;for(let k=0;k<180;k++){const a=k*Math.PI/90+this.t;let d=this.ray(this.p[0],this.p[1],a),h=d<24;if(this.o.dust&&this.rnd()<.02){d=2+this.rnd()*4;h=true}
  const c=Math.cos(a),s=Math.sin(a);for(let q=0;q<d-.4;q+=.5)free.add(id(Math.floor(this.p[0]+c*q),Math.floor(this.p[1]+s*q)));if(h){const X=this.p[0]+c*d,Y=this.p[1]+s*d;hit.add(id(Math.floor(X),Math.floor(Y)));this.near=Math.min(this.near,d)}this.hits.push([this.p[0]+c*d,this.p[1]+s*d,h,a,d])}
  if(!this.back){for(const i of free)if(!hit.has(i))this.L[i]=Math.max(-20,this.L[i]-3);for(const i of hit)this.L[i]=Math.min(40,this.L[i]+8)}}
 plan(){const L=this.L,cl=new Float32Array(W*H).fill(9);for(let y=0;y<H;y++)for(let x=0;x<W;x++)if(L[id(x,y)]>=8)for(let v=-4;v<5;v++)for(let u=-4;u<5;u++){const a=x+u,b=y+v;if(a>=0&&b>=0&&a<W&&b<H)cl[id(a,b)]=Math.min(cl[id(a,b)],Math.hypot(u,v))}
  const pas=new Uint8Array(W*H);for(let y=1;y<H-1;y++)for(let x=1;x<W-1;x++)pas[id(x,y)]=L[id(x,y)]<=-3&&cl[id(x,y)]>=1.5?1:0;this.pas=pas;
  const px=Math.floor(this.p[0]),py=Math.floor(this.p[1]);for(let v=-1;v<2;v++)for(let u=-1;u<2;u++)if(L[id(px+u,py+v)]<8)pas[id(px+u,py+v)]=1;
  const slow=i=>{const m=cl[i]*.5;return m<.76?1.8:m<1.01?1.6:m<1.26?1.25:m<1.51?1.125:1};
  const g=new Float64Array(W*H).fill(1e9),par=new Int32Array(W*H).fill(-1),hp=[[0,id(px,py)]];g[id(px,py)]=0;
  const push=e=>{hp.push(e);let i=hp.length-1;while(i){const j=(i-1)>>1;if(hp[j][0]<=hp[i][0])break;[hp[i],hp[j]]=[hp[j],hp[i]];i=j}},pop=()=>{const r=hp[0],e=hp.pop();if(hp.length){hp[0]=e;let i=0;for(;;){let j=2*i+1;if(j>=hp.length)break;if(j+1<hp.length&&hp[j+1][0]<hp[j][0])j++;if(hp[i][0]<=hp[j][0])break;[hp[i],hp[j]]=[hp[j],hp[i]];i=j}}return r};
  while(hp.length){const[d,i]=pop();if(d>g[i])continue;for(let v=-1;v<2;v++)for(let u=-1;u<2;u++){if(!u&&!v)continue;const j=i+u+v*W;if(!pas[j])continue;const n=d+Math.hypot(u,v)*.5*(slow(i)+slow(j))/2;if(n<g[j]){g[j]=n;par[j]=i;push([n,j])}}}
  this.g=g;const way=i=>{const r=[];while(i>=0){r.push([i%W+.5,Math.floor(i/W)+.5]);i=par[i]}return r.reverse()};
  if(this.back){const b=id(Math.floor(BASE[0]),Math.floor(BASE[1]));if(g[b]<1e8){this.path=way(b);this.goal=[...BASE];this.kind='기지'}return}
  let best=-1,bd=1e9;for(let i=0;i<W*H;i++)if(g[i]<1e8){const d=Math.hypot(i%W+.5-MAN[0],Math.floor(i/W)+.5-MAN[1]);if(d<4.4&&g[i]+3*d<bd){bd=g[i]+3*d;best=i}}
  const F=new Uint8Array(W*H);for(let i=0;i<W*H;i++)if(pas[i]&&g[i]<1e8)for(const j of[i-1,i+1,i-W,i+W])if(L[j]<8&&L[j]>-3){const x=i%W,y=Math.floor(i/W);if(!this.ban.some(q=>Math.hypot(q[0]-x,q[1]-y)<3.2))F[i]=1}
  this.F=F;const seen=new Uint8Array(W*H);this.cl=[];for(let i=0;i<W*H;i++)if(F[i]&&!seen[i]){const q=[i],c=[];seen[i]=1;while(q.length){const a=q.pop();c.push(a);for(let v=-2;v<3;v++)for(let u=-2;u<3;u++){const b=a+u+v*W;if(b>=0&&b<W*H&&F[b]&&!seen[b]){seen[b]=1;q.push(b)}}}
   let m=c[0],s=1e9;for(const a of c){const d=Math.hypot(a%W+.5-MAN[0],Math.floor(a/W)+.5-MAN[1])*.5,n=Math.hypot(a%W-px,Math.floor(a/W)-py)*.5,k=g[a]+d+10*Math.max(0,1-c.length/5)+(n<3?10*(3-n)/3:0);if(k<s){s=k;m=a}}
   this.cl.push({x:m%W+.5,y:Math.floor(m/W)+.5,n:c.length,g:g[m],d:Math.hypot(m%W+.5-MAN[0],Math.floor(m/W)+.5-MAN[1])*.5,gap:10*Math.max(0,1-c.length/5),s,i:m})}
  this.cl.sort((a,b)=>a.s-b.s);
  if(best>=0){this.path=way(best);this.goal=[best%W+.5,Math.floor(best/W)+.5];this.kind='생존자';this.say='생존자에게 가는 길이 열렸습니다. 곧장 갑니다.';return}
  let c=this.cl[0];if(!c){this.path=null;return}
  if(this.kind==='프런티어'&&this.goal){const k=this.cl.find(q=>Math.hypot(q.x-this.goal[0],q.y-this.goal[1])<5);if(k&&k.s<c.s+5)c=k}
  const far=this.goal&&Math.hypot(c.x-this.goal[0],c.y-this.goal[1])>24;this.goal=[c.x,c.y];this.kind='프런티어';this.path=way(c.i);
  this.say=far&&c.g>9?'막다른 길이었습니다. 기억해 둔 다른 입구로 되돌아갑니다.':'모르는 곳과 맞닿은 경계(주황)로 갑니다.'}
 step(dt=.1){if(this.done){this.done+=dt;return}this.scan();this.planned=false;const p=this.p,gd=this.goal?Math.hypot(this.goal[0]-p[0],this.goal[1]-p[1])*.5:9;
  if(this.kind==='프런티어'&&gd<2.2){this.ban.push(this.goal.map(Math.floor));this.next=0}
  const md=Math.hypot(MAN[0]-p[0],MAN[1]-p[1])*.5;if(!this.back&&md<2.7){this.back=true;this.phase='back';this.next=0;this.say='생존자 구조! 지도를 굳히고 가장 빠른 길로 돌아갑니다.'}
  if(this.t>=this.next||!this.path){this.plan();this.next=this.t+2;this.planned=true;this.pt=this.t}
  let v=[0,0];if(this.path&&this.path.length){let j=0,b=1e9;this.path.forEach((q,k)=>{const d=Math.hypot(q[0]-p[0],q[1]-p[1]);if(d<b){b=d;j=k}});
   let c,pull=1;for(const m of[8,4,2]){let k=j,l=0;while(k<this.path.length-1&&l<m){l+=Math.hypot(this.path[k+1][0]-this.path[k][0],this.path[k+1][1]-this.path[k][1]);k++}c=this.path[k];pull=k<this.path.length-1?Math.min(2,8/m):1;let ok=true;for(let q=1;q<=20;q++){const x=p[0]+(c[0]-p[0])*q/20,y=p[1]+(c[1]-p[1])*q/20;if(Math.hypot(x-p[0],y-p[1])>1.2&&!this.pas[id(Math.floor(x),Math.floor(y))]){ok=false;break}}if(ok)break}
   this.carrot=c;v=[.8*(c[0]-p[0])*.5*pull,.8*(c[1]-p[1])*.5*pull]}
  let sp=Math.hypot(...v);if(sp>3){v=v.map(q=>q*3/sp);sp=3}this.fwd=99;if(sp>.01){const u=[v[0]/sp,v[1]/sp];for(const h of this.hits)if(h[2]){const rx=(h[0]-p[0])*.5,ry=(h[1]-p[1])*.5,al=rx*u[0]+ry*u[1],la=Math.abs(rx*u[1]-ry*u[0]);if(al>0&&la<.5)this.fwd=Math.min(this.fwd,al)}
   this.lim=Math.max(.3,Math.min(3,Math.sqrt(6*Math.max(0,this.fwd-.6))));if(sp>this.lim)v=v.map(q=>q*this.lim/sp)}
  for(const h of this.hits)if(h[2]&&h[4]*.5<1){const d=h[4]*.5,u=[Math.cos(h[3]),Math.sin(h[3])],c=v[0]*u[0]+v[1]*u[1],m=2*Math.max(0,d-.5);if(c>m){v[0]-=(c-m)*u[0];v[1]-=(c-m)*u[1]}if(d<.5){v[0]-=.1*u[0];v[1]-=.1*u[1]}}
  const dv=[v[0]-this.v[0],v[1]-this.v[1]],n=Math.hypot(...dv),m=4.6*dt;if(n>m){dv[0]*=m/n;dv[1]*=m/n}this.v=[this.v[0]+dv[0],this.v[1]+dv[1]];
  const q=[p[0]+this.v[0]*dt*2,p[1]+this.v[1]*dt*2];if(!ROCK[id(Math.floor(q[0]),Math.floor(q[1]))])this.p=q;else this.v=[0,0];
  if(Math.hypot(...this.v)>.2){const a=Math.atan2(this.v[1],this.v[0]),d=((a-this.yaw+Math.PI*3)%(2*Math.PI))-Math.PI;this.yaw+=d*.25}
  this.t+=dt;const e=this.trail[this.trail.length-1];if(Math.hypot(this.p[0]-e[0],this.p[1]-e[1])>1)this.trail.push([...this.p]);
  if(this.back&&Math.hypot(this.p[0]-BASE[0],this.p[1]-BASE[1])<1.4&&Math.hypot(...this.v)<1.2){this.done=.01;this.say='기지 위에서 눌러 앉아, 바닥에 닿은 것을 확인하고 착륙했습니다.'}}
}
function drone(c,x,y,a,k=1){c.save();c.translate(x,y);c.rotate(a);c.scale(k,k);c.strokeStyle=css('--text');c.lineWidth=2.5;c.beginPath();c.moveTo(-7,-7);c.lineTo(7,7);c.moveTo(-7,7);c.lineTo(7,-7);c.stroke();
 for(const[u,v]of[[7,7],[7,-7],[-7,7],[-7,-7]]){c.beginPath();c.arc(u,v,5,0,7);c.fillStyle=css('--bg');c.fill();c.lineWidth=1.5;c.stroke()}c.beginPath();c.moveTo(9,0);c.lineTo(-4,5);c.lineTo(-4,-5);c.fillStyle=css('--accent');c.fill();c.restore()}
function draw(cv,s,o={}){const c=cv.getContext('2d'),z=o.zoom;c.setTransform(1,0,0,1,0,0);c.clearRect(0,0,cv.width,cv.height);const k=cv.width/(z?z[2]:W*S);c.scale(k,k);if(z)c.translate(-z[0],-z[1]);
 const col={u:css('--border'),f:css('--surface'),r:css('--text')};c.fillStyle=col.u;c.fillRect(0,0,W*S,H*S);
 for(let y=0;y<H;y++)for(let x=0;x<W;x++){const l=s.L[id(x,y)];if(l<=-3||l>=8){c.fillStyle=l>=8?col.r:col.f;c.fillRect(x*S,y*S,S+.4,S+.4)}else if(o.truth&&!ROCK[id(x,y)]){c.fillStyle=css('--border-bright');c.globalAlpha=.28;c.fillRect(x*S,y*S,S+.4,S+.4);c.globalAlpha=1}}
 if(o.front&&s.F&&!s.back){c.fillStyle=css('--accent');for(let i=0;i<W*H;i++)if(s.F[i]&&s.L[i]<=-3)c.fillRect(i%W*S+1,Math.floor(i/W)*S+1,S-2,S-2)}
 if(o.rays){c.strokeStyle=css('--accent');c.globalAlpha=.22;c.lineWidth=1;c.beginPath();const n=o.rays===true?s.hits.length:o.rays;s.hits.slice(0,n).forEach((h,q)=>{if(o.rays!==true||q%3==0){c.moveTo(s.p[0]*S,s.p[1]*S);c.lineTo(h[0]*S,h[1]*S)}});c.stroke();c.globalAlpha=1;c.fillStyle=css('--accent');s.hits.slice(0,n).forEach(h=>{if(h[2]){c.beginPath();c.arc(h[0]*S,h[1]*S,2.4,0,7);c.fill()}})}
 if(o.trail){c.strokeStyle=css('--text-dim');c.setLineDash([3,5]);c.lineWidth=2;c.beginPath();s.trail.forEach((q,i)=>i?c.lineTo(q[0]*S,q[1]*S):c.moveTo(q[0]*S,q[1]*S));c.stroke();c.setLineDash([])}
 if(o.path&&s.path&&!s.done){c.strokeStyle=css('--accent');c.lineWidth=3.5;c.beginPath();s.path.forEach((q,i)=>i?c.lineTo(q[0]*S,q[1]*S):c.moveTo(q[0]*S,q[1]*S));c.stroke();if(s.carrot){c.beginPath();c.arc(s.carrot[0]*S,s.carrot[1]*S,6,0,7);c.fillStyle=css('--bg');c.fill();c.lineWidth=3;c.stroke()}}
 const lab=(t,x,y)=>{c.font='600 15px '+css('--font-body');c.textAlign='center';c.lineWidth=5;c.strokeStyle=css('--bg');c.strokeText(t,x,y);c.fillStyle=css('--text');c.fillText(t,x,y)};
 if(!o.bare){c.fillStyle=css('--ok');c.beginPath();c.arc(MAN[0]*S,MAN[1]*S,7,0,7);c.fill();lab(s.back?'생존자(구조함)':'생존자',MAN[0]*S,MAN[1]*S-14);c.strokeStyle=css('--text');c.lineWidth=2;c.strokeRect(BASE[0]*S-9,BASE[1]*S-9,18,18);lab('기지',BASE[0]*S,BASE[1]*S+28)}
 if(o.names)s.cl.slice(0,o.names).forEach((q,i)=>{c.beginPath();c.arc(q.x*S,q.y*S,14,0,7);c.fillStyle=i?css('--bg'):css('--accent');c.fill();c.strokeStyle=css('--accent');c.lineWidth=2.5;c.stroke();c.font='700 16px '+css('--font-body');c.textAlign='center';c.fillStyle=i?css('--text'):css('--bg');c.fillText('ABCDE'[i],q.x*S,q.y*S+6)});
 drone(c,s.p[0]*S,s.p[1]*S,s.yaw,1.25)}
// 재생 장치: 화면에 보일 때만 움직인다
function player(root,tick,paint,reset){let on=!matchMedia('(prefers-reduced-motion: reduce)').matches,vis=false,last=0,acc=0,rate=1.5;const b=root.querySelector('[data-play]'),r=root.querySelector('[data-reset]'),sp=root.querySelector('[data-rate]');
 const lab=()=>{if(b)b.textContent=on?'멈춤':'재생'};if(b)b.onclick=()=>{on=!on;lab()};if(r)r.onclick=()=>{reset();on=true;lab();paint()};if(sp)sp.oninput=()=>rate=+sp.value;if(sp)rate=+sp.value;lab();
 new IntersectionObserver(e=>vis=e[0].isIntersecting).observe(root);const f=t=>{const d=Math.min(.1,(t-last)/1000);last=t;if(on&&vis){acc+=d*rate;let n=0;while(acc>=.1&&n++<6){tick();acc-=.1}if(n)paint()}requestAnimationFrame(f)};requestAnimationFrame(f);paint()}
const $=(q,r=document)=>r.querySelector(q);
function startAll(){
 {const r=$('#f-mission'),cv=$('canvas',r);let s=new Sim;s.scan();const st=[...r.querySelectorAll('[data-st]')];
  player(r,()=>{s.step();if(s.done>4)s=new Sim},()=>{draw(cv,s,{rays:$('#o-ray').checked,front:1,path:1,trail:1,truth:$('#o-truth').checked});$('#m-say').textContent=s.say;$('#m-t').textContent=s.t.toFixed(1)+'초';
   const sp=Math.hypot(...s.v);$('#v-map').textContent=s.back?'지도를 굳힘':'아는 칸 '+s.L.reduce((a,b)=>a+(b<=-3||b>=8),0)+'개';$('#v-goal').textContent=s.kind||'없음';$('#v-carrot').textContent=s.carrot?(Math.hypot(s.carrot[0]-s.p[0],s.carrot[1]-s.p[1])*.5).toFixed(1)+' m 앞':'없음';$('#v-lim').textContent=s.fwd>20?'앞이 비어 있음':'앞 바위 '+s.fwd.toFixed(1)+' m';$('#v-v').textContent=sp.toFixed(1)+' m/s';
   st[1].classList.toggle('on',s.t-(s.pt??-9)<.45);st[3].classList.toggle('on',s.fwd<2.1)},()=>{s=new Sim;s.scan()})}
 {const r=$('#f-lidar'),cv=$('canvas',r);let s,n;const go=()=>{s=new Sim;s.p=[30,31];s.yaw=.8;s.scan();s.L.fill(0);n=0};go();
  player(r,()=>{n+=3;if(n>230)n=0},()=>{const m=Math.min(180,n);const L=new Int8Array(W*H);for(const h of s.hits.slice(0,m)){for(let q=0;q<h[4]-.4;q+=.5){const i=id(Math.floor(s.p[0]+Math.cos(h[3])*q),Math.floor(s.p[1]+Math.sin(h[3])*q));if(L[i]<8)L[i]=-3}if(h[2])L[id(Math.floor(h[0]),Math.floor(h[1]))]=8}s.L=L;draw(cv,s,{rays:Math.max(1,m),bare:1,zoom:[60,80,560]})},go)}
 {const r=$('#f-vox'),row=$('#vx'),N=9;let L;const show=m=>{row.innerHTML=L.map((l,i)=>`<i class="${l>=8?'rk':l<=-3?'fr':''}${i===m?' hot':''}"><b>${l>0?'+'+l:l}</b><small>${l>=8?'바위':l<=-3?'빈 곳':'모름'}</small></i>`).join('')};
  const rs=()=>{L=Array(N).fill(0);show(-1);$('#vx-say').textContent='처음에는 모두 0점, 곧 "모름"입니다.'};rs();
  $('#b-beam').onclick=()=>{for(let i=0;i<7;i++)L[i]=Math.max(-20,L[i]-3);L[7]=Math.min(40,L[7]+8);show(7);$('#vx-say').textContent='빛이 지나간 7칸은 3점씩 내려가고, 부딪힌 8번째 칸은 8점 올랐습니다.'};
  $('#b-dust').onclick=()=>{for(let i=0;i<3;i++)L[i]=Math.max(-20,L[i]-3);L[3]=Math.min(40,L[3]+8);show(3);$('#vx-say').textContent='먼지에 부딪혀 4번째 칸이 올랐습니다. "빛 쏘기"를 몇 번 누르면 다시 지워집니다.'};$('#b-clr').onclick=rs}
 {const r=$('#f-goal'),cv=$('canvas',r);const s=new Sim;let n=0;while(n++<900){s.step();if(s.planned&&s.p[0]>15&&s.cl.filter(q=>q.n>2).length>1&&s.cl.length>1)break}
  draw(cv,s,{names:Math.min(3,s.cl.length),front:1,path:1,zoom:[0,40,620]});$('#g-tab').innerHTML=s.cl.slice(0,3).map((q,i)=>`<tr><td><b>${'ABC'[i]}</b></td><td>${q.g.toFixed(0)}</td><td>${q.d.toFixed(0)}</td><td>${q.gap.toFixed(0)}</td><td><b>${(q.g+q.d+q.gap).toFixed(0)}</b>${i?'':' ← 선택'}</td></tr>`).join('')}
 {const r=$('#f-brake'),cv=$('canvas',r),c=cv.getContext('2d');let x=0,v=0,h=0;const go=()=>{x=0;v=0;h=0};player(r,()=>{const d=8-x,l=Math.max(0,Math.min(3,Math.sqrt(6*Math.max(0,d-.6))));v+=Math.max(-.46,Math.min(.46,l-v));x+=v*.1;if(v<.12&&x>5&&++h>15)go()},()=>{const k=cv.width/1000,X=60+x*100;c.setTransform(k,0,0,k,0,0);c.clearRect(0,0,1000,220);c.fillStyle=css('--text');c.fillRect(860,20,140,150);c.fillStyle=css('--accent-dim');c.fillRect(X,70,860-X,50);c.fillStyle=css('--border');c.fillRect(800,70,60,50);drone(c,X,95,0,2);c.font='600 18px '+css('--font-body');c.fillStyle=css('--text');c.textAlign='left';c.fillText(`바위까지 ${(8-x).toFixed(1)} m`,60,40);c.fillText(`속도 ${v.toFixed(1)} m/s`,260,40);c.fillStyle=css('--border');c.fillRect(60,185,300,14);c.fillStyle=css('--accent');c.fillRect(60,185,v*100,14);c.fillStyle=css('--text-dim');c.textAlign='center';c.font='500 16px '+css('--font-body');c.fillText('여유 0.6 m',830,200)},go)}
 {const r=$('#f-real'),cv=$('canvas',r),c=cv.getContext('2d'),im=$('#realmap'),T=REAL.t;let i=0;const X=p=>(p[1]-REAL.x0)*2,Y=p=>(REAL.y1-p[2])*2;const seg=(a,b,w,al)=>{c.globalAlpha=al;c.lineWidth=w;c.beginPath();for(let k=a;k<=b;k++)k>a?c.lineTo(X(T[k]),Y(T[k])):c.moveTo(X(T[k]),Y(T[k]));c.stroke();c.globalAlpha=1};
  const paint=()=>{const k=cv.width/REAL.w;c.setTransform(k,0,0,k,0,0);c.imageSmoothingEnabled=false;c.clearRect(0,0,REAL.w,REAL.h);c.drawImage(im,0,0,REAL.w,REAL.h);const j=Math.min(i,T.length-1),R=T.findIndex(q=>q[4]==='back');c.strokeStyle='#d9480f';seg(0,Math.min(j,R),1.8,.9);if(j>R){c.strokeStyle='#1864ab';seg(R,j,1.8,.9)}c.fillStyle='#d9480f';const s=REAL.man;c.beginPath();c.arc(X(T[R]),Y(T[R]),3.5,0,7);c.fillStyle='#2b8a3e';c.fill();c.beginPath();c.arc(X(T[j]),Y(T[j]),4,0,7);c.fillStyle='#fff';c.fill();c.strokeStyle='#111';c.lineWidth=1.6;c.stroke();
   $('#r-say').textContent=`${T[j][0].toFixed(0)}초 · 높이 ${T[j][3].toFixed(0)} m · `+({enter:'입구로 들어갑니다',explore:'모르는 길을 찾으며 들어갑니다',back:'생존자를 구조하고 돌아갑니다',home:'기지에 착륙합니다'})[T[j][4]]};
  const go=()=>i=0;im.complete?0:im.onload=paint;player(r,()=>{i++;if(i>T.length+30)i=0},paint,go)}
}
startAll();
