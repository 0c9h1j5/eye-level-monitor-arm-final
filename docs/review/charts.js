"use strict";
const $ = id => document.getElementById(id);
function insert(id, html) { if ($(id)) $(id).innerHTML=html; }
function table(id, headings, rows) {
  const tr = (row, tag) => "<tr>"+row.map(v=>"<"+tag+">"+v+"</"+tag+">").join("")+"</tr>";
  insert(id, "<table><thead>"+tr(headings,"th")+"</thead><tbody>"+rows.map(r=>tr(r,"td")).join("")+"</tbody></table>");
}
const colors=["#08695c","#ad5030","#335ba0","#835082"];
function line(id, series, min, max, unit, marks=[]) {
  const left=84, x=t=>left+850*(t-min)/(max-min);
  const limit=Math.ceil(Math.max(...series.flatMap(s=>s.values.map(pair=>pair[1])))*2)/2;
  const y=v=>264-195*v/limit;
  const text=(u,v,s,align="middle")=>`<text x="${u}" y="${v}" fill="#224641" text-anchor="${align}">${s}</text>`;
  let svg='<svg viewBox="0 0 1000 320" role="img" font-size="19" aria-label="'+unit+'">'+text(left,28,unit,"start");
  for(let i=0;i<=4;i++){
    const val=i*limit/4;
    svg+=`<path d="M84,${y(val)}H934" stroke="#bdceca"/>`+text(69,y(val)+6,Number(val.toFixed(2)),"end");
    svg+=text(left+850*i/4,298,(min+(max-min)*i/4).toFixed(2)+" s");
  }
  series.forEach(({name,values},i)=>{
    const points=values.map(([t,v])=>x(t)+","+y(v)).join(" ");
    svg+=`<polyline fill="none" stroke="${colors[i]}" stroke-width="3" points="${points}"/>`;
    if(name)svg+=`<path d="M${466+i*122} 23h32" stroke="${colors[i]}" stroke-width="5"/>`+text(505+i*122,30,name,"start");
  });
  for(const [t,name,anchor] of marks){
    svg+=`<path d="M${x(t)} 64V265" stroke="#a8492e" stroke-dasharray="5 4" stroke-width="2"/>`+text(x(t),53,name,anchor);
  }
  insert(id,svg+"</svg>");
}
const trial=data.review, clip=data.composite.loop;
line("timeline",[{name:"",values:clip.motion.filter(r=>r.t>=1&&r.t<=2).map(r=>[r.t,r.peak_deg_s])}],
     1,2,"최대 관절 속도 (°/s)",[[1.5,"주먹 등장","end"],[clip.stop_command,"정지 명령","start"],[clip.stopped,"정지","middle"]]);
const nameMap={clean:"정상",fist:"주먹",key:"정지키",object:"물체 진입",old:"과거 깊이",missing:"지도 누락"};
table("runs",["입력","명령 (s)","정지 (s)","추가 이동 (mm)","간격 하한 (mm)"],
trial.runs.map(r=>[nameMap[r.case],r.command?.toFixed(3)??"—",r.stopped?.toFixed(3)??"—",r.extra_mm?.toFixed(2)??"—",["old","missing"].includes(r.case)?"미측정":r.gap_mm.toFixed(2)]));
table("dynamic",["조건","감지 전 mm","제동 mm","정지 s","하한 mm"],
 [trial.runs.find(r=>r.case==="object"),trial.veto[0],trial.independent,trial.veto[1]].map(r=>[
 (r.case==="late"?"독립":"회귀")+(r.fast?" 선정지":" 기존"), r.pre_mm.toFixed(2),r.braking_mm.toFixed(2),r.stopped.toFixed(3),r.gap_mm.toFixed(2)]));
const actionLabels={"Fist_picture.jpg":"독립 주먹","Typing_hands.jpg":"독립 타자","closed.jpg":"주먹 사진 A","rock.png":"주먹 사진 B","cup.jpg":"컵 사진","typing.webm":"타자 영상"};
const yn=b=>b==null?"미검출":b?"예":"아니요";
table("actions",["표본","손 검출 / 전체","기본","수정 전","수정 후"],
data.actions.map(r=>[actionLabels[r.sample],r.detected_hand_frames+" / "+r.frames,yn(r.base_stop),yn(r.previous_stop),yn(r.fused_stop)]));
function control(){
  const rows=trial.servo.filter(r=>r.phase===($("phase")?.value??"step"));
  const names=["기존","P","PD","PID"];
  line("tracking",rows.map((r,i)=>({name:names[i],values:r.peak_error_trace_deg.slice(0,51).map((v,k)=>[.002+.02*k,v])})),0,1.002,"초기 1초의 최대 각도 오차 (°)");
  table("metrics",["제어","초과 (°)","끝 오차 (°)","정착 (s)","진동 (°)","범위 밖 표본"],
    rows.map((r,i)=>[names[i],r.overshoot_deg.toFixed(3),r.residual_deg.toFixed(3),r.settled_s?.toFixed(3)??"미정착",r.ripple_deg.toFixed(3),r.outside_samples]));
}
control();
if($("phase"))$("phase").onchange=control;
let path='<svg viewBox="0 0 1000 300" role="img" aria-label="전환 시각별 최소 눈 거리" font-size="22">';
Object.entries(trial.recline).forEach(([range,v],i)=>{
  path+=`<text x="40" y="${40+55*i}">${range} s</text><rect x="220" y="${17+55*i}" width="${v*960}" height="28" fill="${v<.5?colors[1]:colors[0]}"/><text x="${235+v*960}" y="${40+55*i}">${(100*v).toFixed(2)} cm</text>`;
});
insert("distance",path+"</svg>");
if(data.audit)table("baseline",["기존 평가","통과","50 mm 고정","내림 없음","서기 최장 진입"],
["basic","stand"].map((n,i)=>{const a=data.audit[n];return [i?"앉기 출발":"기본",a.passed+"/60",a.passed_50mm+"/60",a.passed_0mm+"/60",a.latest_stand_entry_s+" s"]}));
const retryStop=data.retry.find(([,speed])=>speed<0.5)[0];
line("retry", [{name:"",values:data.retry}], 5.1, 5.3, "후퇴 유지 명령 이후 최대 관절 속도 (°/s)",
     [[5.1,"유지 명령","start"],[retryStop,retryStop.toFixed(3)+"초 · 0.5°/s 미만","middle"]]);
