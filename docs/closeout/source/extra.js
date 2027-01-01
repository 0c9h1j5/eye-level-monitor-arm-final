const retries=data.retries;
const extended=retries[0];
line("extension",[{name:"",values:data.chart.map(([t,v])=>[t,v])}],5.4,9.5,
     "연장 두 사례의 최대 관절 속도 (°/s) · 두 궤적 일치",
     [[5.4,"재출발","start"],[7.4,"유지 명령","end"],[7.494,"정지 기준","start"]]);
table("endpoints",["시각 (s)","상태","최대 속도 (°/s)","최대 오차 (°)","화면 Y (mm)"],
      ["start","prefix","hold","stopped","last"].map(key=>{
        const x=extended[key],fmt=n=>Math.abs(n)<.0005?"< 0.001":n.toFixed(3);
        return [x.t.toFixed(3),x.state,fmt(x.max_speed),fmt(x.max_error_deg),x.y_mm.toFixed(3)];
      }));
table("axes",["축","목표 (°)","9.5초 실제 (°)","최고 속도 (°/s)","7.4초 속도 (°/s)"],
      extended.goal_deg.map((goal,i)=>{
        const fmt=n=>(Math.abs(n)<.0005?0:n).toFixed(3);
        return ["J"+(i+1),fmt(goal),fmt(extended.last.q_deg[i]),fmt(extended.peak_deg_s[i]),fmt(extended.hold.v_deg_s[i])];
      }));
table("geometry",["진입 / 깊이","명령 전 mm","제동 중 mm","최소 mm","겹친 표본 / 전체"],
      data.intrusions.map(r=>[(r.case==="object"?"A":"B")+(r.fast?" / 별도":" / 주"),
        r.pre.min_mm.toFixed(2),r.braking.min_mm.toFixed(2),r.present.min_mm.toFixed(2),
        r.present.overlap_samples+" / "+r.present.count]));
insert("tail",extended.after_stop_mm.toFixed(3));
insert("geometry-note","네 조건 모두 첫 표본부터 화면판과 상자가 겹쳤다. 경고를 앞당겨도 이 조건의 최초 겹침은 피할 수 없었다.");
insert("regression","3f54517에서 기존 시험 907개와 통합 시험 73개 통과. 두 대본은 이전 판과 결과가 같다.");
