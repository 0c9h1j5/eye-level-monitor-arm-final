# D06-3 이전 이력 — v3 DH 파라미터와 정기구학

[PR #13](https://github.com/0c9h1j5/eye-level-monitor-arm/pull/13)의 c81270a에서 옮긴 표다. 현재 시험은 [외형 4차](D06-3_mechanism_history.md#dh-파라미터와-정기구학)만 다룬다.

당시 모델 `models/monitor_arm_v3.xml`의 **표준 DH**다: `T(i−1→i) = Rz(θ)·Tz(d)·Tx(a)·Rx(α)`. q는 MuJoCo 관절각이고 도는 방향도 같다. 수정 DH(Craig) 표는 두지 않는다. 쓰는 코드가 없고, 표가 둘이면 섞어 쓰기 쉽다.

**0° 자세**(q 6개가 모두 0): 윗팔·앞팔이 위(+z)로 곧게 서고, 화면은 수직으로 사용자 쪽(−y)을 본다. 관절 축은 J1 +z, J2 +x, J3 +x, J4 +z, J5 +x, J6 +y다. tip은 월드 (−0.450, 0.139, 1.72315) m, tip site 축은 월드 축과 같다.

<table>
<tr><th width="90" align="left">i</th><th width="140" align="left">θ (q + 보정)</th><th width="90" align="left">d (mm)</th><th width="90" align="left">a (mm)</th><th width="80" align="left">α</th><th width="110" align="left">q 범위</th></tr>
<tr><td nowrap>1 (J1)</td><td>q1 + 90°</td><td>180</td><td>0</td><td>+90°</td><td>±150°</td></tr>
<tr><td nowrap>2 (J2)</td><td>q2 + 90°</td><td>0</td><td>450</td><td>0°</td><td>±110°</td></tr>
<tr><td nowrap>3 (J3)</td><td>q3 + 90°</td><td>0</td><td>0</td><td>+90°</td><td>±150°</td></tr>
<tr><td nowrap>4 (J4)</td><td>q4</td><td>300</td><td>0</td><td>−90°</td><td>±150°</td></tr>
<tr><td nowrap>5 (J5)</td><td>q5 − 90°</td><td>0</td><td>80</td><td>+90°</td><td>±150°</td></tr>
<tr><td nowrap>6 (J6)</td><td>q6 + 180°</td><td>−131</td><td>6.85</td><td>0°</td><td>±150°</td></tr>
</table>

- **{0}** = `arm_base`: 원점 월드 (−0.45, 0.27, 0.72) m, 축 방향은 월드와 같다.
- **d1 180** = J1 높이 105 + J2까지 75 mm. **a5 80**은 J5 → J6 피벗의 앞팔 축 방향 거리다.
- **d6 −131** = 피벗의 화면 쪽 56 + 피벗 → tip 75 mm. z5는 J6 축(+y, 벽 쪽)이라 화면 쪽이 음수다.
- **a6 6.85**: tip은 J6 축에서 6.85 mm 아래에 있다(위 치수 표). 이 값을 빼면 위치가 6.85 mm 어긋난다.
- **{6}** 원점은 `tip` site(= `monitor_screen_center`와 같은 점)다. 방향은 `R_tip = R_06 · TOOL_R`, `TOOL_R = [[0, 0, −1], [−1, 0, 0], [0, 1, 0]]`(tip site x = −y6, y = z6, z = −x6).
