/*
  누수알림기 알림 서버 (Firebase Cloud Functions, 2세대)
  - leakAlert  : 장치가 /leak/{코드}/alerts 에 알림을 쓰면 → 고객 폰(/leak/{코드}/tokens)과 관리자 폰(/leakAdmin/tokens)으로 푸시
                 학습 기간(설치 후 1달) 중 미세누수 알림은 관리자에게만 보냄
  - leakOffline: 30분마다 장치 연결을 확인 → 90분 넘게 소식이 없으면 한 번 알림
  - leakWeekly : 매주 월요일 아침 9시, 지난 7일 물 사용 요약을 고객 폰으로 (사고는 그때그때 바로 알림)
  - leakAdmin  : 관리 화면(leak-admin.html)용 창구. 고객 목록은 DB에서 아무나 못 읽게 막고, 관리 키가 맞을 때만 이걸로 보여 줌
  LK-2.1 추가
  - leakFreeze : 11~3월 매시간, 설치 위치(배관 지도의 위도·경도) 날씨 예보(Open-Meteo, 키 없음)를 받아
                 "앞으로 12시간 최저기온 ≤ 기준(기본 -8℃) + 6시간 넘게 물 안 씀 + 물 틀어둠 아님"이면 동파 주의 알림(12시간에 한 번)
                 예보는 /leak/{코드}/wx 에 남겨 둠(잠금 중 압력 상승 알림을 관리자가 판단할 때 씀)
  - leakWfIndex: 장치가 파형(/leak/{코드}/wf)을 올리면 목록(/leakWf/{코드})에 요약만 적음 (관리화면·정리용)
  - leakWfClean: 매일 새벽, 30일 지난 파형 중 "보관" 표시 없는 것을 지움. 출동 결과를 기록하면 그 알림 앞뒤 파형은 보관
  - press_rise(잠금 중 압력 상승)·temp_unsure(온도 때문에 판정 보류)는 관리자에게만 보냄
  배포: leak/설치안내.md 의 "알림 서버 올리기" 참고
*/
const { onValueCreated } = require("firebase-functions/v2/database");
const { onSchedule } = require("firebase-functions/v2/scheduler");
const { onRequest } = require("firebase-functions/v2/https");
const admin = require("firebase-admin");

admin.initializeApp();
const REGION = "asia-southeast1";
const INSTANCE = "daewon-booking-default-rtdb";
const APP = "https://cdh7657.github.io/nusu/";
const ICON = APP + "leak/icon.png";

// v2(보일러실 밸브형) 알림 문구. valve: 알림 때 밸브 상태
// 열린 상태 알림은 밸브를 잠그지 않는 게 기본(고객이 잠그기를 누르거나 자동 잠금을 켰을 때만 잠김).
// [제목, 밸브가 열려 있을 때 본문, 장치가 잠갔을 때 본문]
const W2 = {
  burst: ["🚨 물이 아주 많이 흐르고 있어요", "배관이 터졌을 수 있어요. 쓰는 중이 아니면 눌러서 '안 써요(잠그기)'를 눌러 주세요.", "배관이 터졌을 수 있어 밸브를 잠갔어요. 눌러서 확인해 주세요."],
  unexplained: ["💧 아무도 수도를 안 틀었는데 물이 흘러요", "쓰는 중인지 눌러서 알려 주세요. 안 쓰시면 '안 써요'를 누르면 잠그고 점검해요.", "밸브를 잠갔어요. 눌러서 확인해 주세요."],
  residual: ["💧 수도를 잠근 뒤에도 물이 조금씩 흘러요", "변기·수전이 새는지 눌러서 확인해 주세요."],
  continuous: ["💧 물이 오래 계속 흐르고 있어요", "쓰는 중인지 눌러서 알려 주세요. 안 쓰시면 '안 써요'를 누르면 잠그고 점검해요.", "밸브를 잠갔어요. 눌러서 확인해 주세요."],
  away_use: ["🚨 집을 비운 동안 물이 흘렀어요", "눌러서 확인해 주세요. 잠그려면 '안 써요'를 눌러 주세요.", "밸브를 잠갔어요. 눌러서 확인해 주세요."],
  // 12/16·17: 평소에는 시험 뒤 다시 열고 알림(고객이 잠그기를 고름), 집 비움 중이면 잠근 채 둠
  hold_leak: ["🚨 물을 안 쓰는데 배관 압력이 빠져요 (누수)", "밸브는 다시 열어 두었어요. 새는 곳을 막으려면 앱에서 '잠그기'를 누르고 출동 접수해 주세요.", "집을 비운 동안이라 밸브를 잠가 두었어요. 쓰실 땐 앱에서 '밸브 열기'를 누르고 출동 접수해 주세요."],
  closed_drop: ["🚨 잠가 둔 동안 압력이 빠졌어요 (누수 의심)", "눌러서 확인해 주세요.", "집을 비운 동안이라 밸브를 잠가 두었어요. 눌러서 확인해 주세요."],
  protect: ["🔒 대답이 없어 밸브를 잠갔어요", "물을 쓰실 땐 앱에서 '밸브 열기'를 눌러 주세요."],
  valve_fault: ["⚠️ 밸브가 제대로 안 열린 것 같아요", "물이 안 나오면 밸브 옆 손잡이로 직접 열고 접수해 주세요."],
  night_flow: ["💧 새벽에도 물이 조금씩 계속 흘러요 (3일째)", "미세누수일 수 있어요. 눌러서 확인해 주세요."],
  sensor: ["⚠️ 누수감지기 센서 이상", "유량계나 압력센서 연결을 점검해야 해요. 접수해 주세요."],
  // LK-2.1 (동파 위험은 보조 기능: 알림만, 밸브는 안 움직임)
  cold: ["🥶 보일러실 배관이 아주 차가워요", "보일러·난방이 꺼졌을 수 있어요. 확인해 주세요."],
  trickle_stop: ["🥶 틀어 둔 물이 멈췄어요", "배관이 얼었을 수 있어요. 직접 잠그셨다면 앱에서 '물 틀어둠'을 꺼 주세요."],
  freeze_risk: ["❄️ 오늘 밤 동파 주의", "물을 오래 안 쓰셨어요. 수도를 조금 틀어 두고 앱에서 '물 틀어둠'을 켜 주세요."],
  cold_locked: ["🥶 밸브가 잠긴 채 배관이 아주 차가워요", "얼 수 있어요. 앱에서 '밸브 열기'를 누르거나 출동 접수를 골라 주세요."],
  fixture_leak: ["💧 물을 안 쓰는데 일정한 간격으로 조금씩 물이 들어가요", "변기 물탱크나 수전이 새는 것 같아요. 변기 물이 계속 흐르는지 확인해 주세요."],
  heat_leak: ["💧 보일러에 물이 계속 들어가요 (난방배관 누수 의심)", "보충수는 필요할 때만 잠깐 들어가야 해요. 난방배관·분배기 점검이 필요해요. 접수해 주세요."],
  // 12/17 저녁: 보일러 급수 분기 밸브 뒤 + F2, TS2
  hot_leak: ["🚨 온수를 안 쓰는데 보일러로 물이 계속 들어가요 (온수 배관 누수 의심)", "쓰는 중인지 눌러서 알려 주세요. 안 쓰시면 '안 써요'를 누르면 잠그고 점검해요. 잠그면 온수와 난방 보충수도 같이 끊겨요.", "밸브를 잠갔어요. 온수와 난방 보충수도 같이 끊겼어요. 눌러서 확인해 주세요."],
  temp_fault: ["⚠️ 배관 온도센서가 안 읽혀요", "동파 알림을 못 할 수 있어요. 겨울에는 빨리 점검해야 해요. 접수해 주세요."],
  press_rise: ["[관리자] 잠긴 동안 압력이 올라요", "온도로 설명되지 않는 상승. 바깥 노출 배관 결빙 또는 온수기 가열일 수 있음"],
  temp_unsure: ["[관리자] 온도 변화로 점검 판정 보류", "잠금 점검 중 배관 온도가 크게 변해 다시 점검함. 반복되면 온도센서 위치·온수 센서 확인"],
};
const ADMIN_ONLY = { press_rise: 1, temp_unsure: 1 };
// LK-2.2 전동볼밸브: valve_fault 의 info 값으로 종류를 나눔
const VALVE_FAULT = {
  1: ["⚠️ 밸브가 끝까지 안 잠겨요", "잠근 뒤에도 물이 지나가서 다시 열어 두었어요. 밸브 점검이 필요해요. 접수해 주세요."],
  3: ["⚠️ 밸브가 움직이지 않아요 (고착)", "10초 안에 끝까지 못 돌았어요. 물이 안 나오면 밸브 손잡이로 직접 열고 접수해 주세요."],
  4: ["⚠️ 밸브가 중간에 멈춰 있어요", "물이 약하게 나올 수 있어요. 밸브 손잡이로 끝까지 열고 접수해 주세요."],
  5: ["ℹ️ 밸브를 손잡이로 돌린 것 같아요", "장치가 둔 위치와 달라요. 일부러 돌리신 게 아니면 접수해 주세요."],
};
function words(a, owner) {
  const house = owner.house || owner.name || "우리 집";
  const learn = a.learning ? "[학습 중·관리자만] " : "";
  if (a.type === "valve_fault" && VALVE_FAULT[Math.round(a.info)]) {
    const w = VALVE_FAULT[Math.round(a.info)]; return { title: learn + w[0], body: `${house} · ${w[1]}` };
  }
  if (W2[a.type]) {
    const w = W2[a.type], body = (a.valve === "closed" && w[2]) ? w[2] : w[1];
    return { title: learn + w[0], body: `${house} · ${body}` };
  }
  if (a.type === "flow") return {
    title: learn + "🚨 물이 1시간 넘게 계속 흐르고 있어요",
    body: `${house} · 물을 쓰는 중이 아니라면 계량기 밸브를 잠그고 눌러 주세요.`,
  };
  if (a.type === "offline") return {
    title: "📡 누수알림기 연결이 끊겼어요",
    body: `${house} · 전원이나 와이파이를 확인해 주세요. 정전이면 전기가 들어오면 다시 연결돼요.`,
  };
  const per = a.period ? ` (${Math.round(a.period)}초마다 채움)` : "";
  return {
    title: learn + "💧 물을 안 쓰는데 조금씩 새는 것 같아요",
    body: `${house} · 감압밸브가 혼자 물을 채우고 있어요${per}. 눌러서 확인해 주세요.`,
  };
}

async function push(tokensRef, tokens, msg, link, tag) {
  const entries = Object.entries(tokens || {});
  const bad = [];
  await Promise.all(entries.map(async ([k, token]) => {
    if (typeof token !== "string") return;
    try {
      await admin.messaging().send({
        token,
        notification: { title: msg.title, body: msg.body },
        data: { link, tag },
        webpush: {
          fcmOptions: { link },
          notification: { icon: ICON, badge: ICON, tag, renotify: true, requireInteraction: true, vibrate: [300, 150, 300, 150, 600] },
          headers: { Urgency: "high", TTL: "86400" },
        },
      });
    } catch (e) {
      const c = e && e.code || "";
      if (/registration-token-not-registered|invalid-registration-token|invalid-argument/.test(c)) bad.push(k);
      else console.error("push 실패", c, e && e.message);
    }
  }));
  // 앱을 지운 폰 등 더는 못 받는 주소는 정리
  await Promise.all(bad.map((k) => tokensRef.child(k).remove()));
  return entries.length - bad.length;
}

exports.leakAlert = onValueCreated(
  { ref: "/leak/{dev}/alerts/{aid}", instance: INSTANCE, region: REGION },
  async (ev) => {
    const a = ev.data.val() || {};
    const { dev, aid } = ev.params;
    const db = admin.database();
    const [ownerS, tokS, admS] = await Promise.all([
      db.ref(`leak/${dev}/owner`).get(),
      db.ref(`leak/${dev}/tokens`).get(),
      db.ref("leakAdmin/tokens").get(),
    ]);
    const owner = ownerS.val() || {};
    const msg = words(a, owner);
    if (a.type === "press_rise") {  // 관리자가 판단할 수 있게 바깥 기온을 붙임
      const wx = (await db.ref(`leak/${dev}/wx`).get()).val();
      if (wx && wx.now != null) msg.body += ` · 바깥 지금 ${wx.now}℃, 12시간 최저 ${wx.min12}℃`;
    }
    if (a.tc != null) msg.body += ` · 배관 ${a.tc}℃`;
    const tag = `leak-${dev}`;
    const custLink = `${APP}?go=leakalert&dev=${dev}&a=${aid}`;
    const admLink = `${APP}leak-admin.html?dev=${dev}`;
    const n1 = (a.learning || a.adm || ADMIN_ONLY[a.type]) ? 0 : await push(db.ref(`leak/${dev}/tokens`), tokS.val(), msg, custLink, tag);
    const n2 = await push(db.ref("leakAdmin/tokens"), admS.val(), {
      title: msg.title, body: `${owner.name || ""} ${owner.phone || ""} · ${msg.body}`.trim(),
    }, admLink, tag);
    await db.ref(`leakIndex/${dev}`).update({ last: { type: a.type || "", t: a.t || Math.floor(Date.now() / 1000), aid, learning: !!a.learning } });
    await ev.data.ref.update({ sent: { cust: n1, adm: n2, at: Date.now() } });
  }
);

exports.leakOffline = onSchedule(
  { schedule: "every 30 minutes", region: REGION, timeZone: "Asia/Seoul" },
  async () => {
    const db = admin.database();
    const idx = (await db.ref("leakIndex").get()).val() || {};
    const now = Math.floor(Date.now() / 1000);
    for (const [dev, v] of Object.entries(idx)) {
      if (!v || !v.seen) continue;
      const off = now - v.seen > 90 * 60;
      if (off && !v.offAt) {
        await db.ref(`leakIndex/${dev}/offAt`).set(now);
        // 장치 대신 서버가 알림을 씀 → leakAlert가 푸시를 보냄
        await db.ref(`leak/${dev}/alerts`).push({ type: "offline", t: now, learning: false });
      } else if (!off && v.offAt) {
        await db.ref(`leakIndex/${dev}/offAt`).remove();
      }
    }
  }
);

// 주간 보고: 장치가 1시간마다 올리는 hist(v2: vol·qMax·closed·opens·qNight)를 7일치 합산
exports.leakWeekly = onSchedule(
  { schedule: "0 9 * * 1", region: REGION, timeZone: "Asia/Seoul" },
  async () => {
    const db = admin.database();
    const idx = (await db.ref("leakIndex").get()).val() || {};
    const d = new Date(Date.now() + 9 * 3600e3 - 7 * 86400e3);  // 한국 시각 7일 전
    const from = String(d.getUTCFullYear() * 1000000 + (d.getUTCMonth() + 1) * 10000 + d.getUTCDate() * 100);
    for (const dev of Object.keys(idx)) {
      const [hS, ownS, tokS, alS] = await Promise.all([
        db.ref(`leak/${dev}/hist`).orderByKey().startAt(from).get(),
        db.ref(`leak/${dev}/owner`).get(), db.ref(`leak/${dev}/tokens`).get(),
        db.ref(`leak/${dev}/alerts`).orderByChild("t").startAt(Math.floor(Date.now() / 1000) - 7 * 86400).get(),
      ]);
      const H = hS.val(); if (!H) continue;
      let vol = 0, closed = 0, n = 0, qN = [];
      for (const v of Object.values(H)) {
        if (!v || v.vol == null) continue;  // v1 장치는 건너뜀
        vol += +v.vol || 0; closed += +v.closed || 0; n++;
        if (v.qNight != null) qN.push(+v.qNight);
      }
      if (!n) continue;
      const al = Object.values(alS.val() || {}).filter((a) => a && a.type !== "offline").length;
      const night = qN.length ? Math.min(...qN) : null;
      const owner = ownS.val() || {};
      const rep = { from, t: Math.floor(Date.now() / 1000), vol: Math.round(vol), perDay: Math.round(vol / 7),
        closedPct: Math.round(closed / (n * 3600) * 100), alerts: al, nightMin: night };
      await db.ref(`leak/${dev}/weekly/${from}`).set(rep);
      const msg = {
        title: al ? `📋 지난주 물 사용 · 알림 ${al}번` : "📋 지난주 물 사용 · 이상 없음",
        body: `${owner.house || "우리 집"} · 7일 ${rep.vol}L (하루 ${rep.perDay}L)` + (night != null && night > 0.05 ? ` · 새벽에도 조금씩 흐름 ${night.toFixed(2)}L/분` : ""),
      };
      await push(db.ref(`leak/${dev}/tokens`), tokS.val(), msg, `${APP}?go=leak&dev=${dev}`, `leakw-${dev}`);
    }
  }
);

// ---------------- LK-2.1 동파 주의 (날씨 예보 + 물 안 쓴 시간) ----------------
async function forecast(lat, lon) {
  const u = `https://api.open-meteo.com/v1/forecast?latitude=${lat}&longitude=${lon}&hourly=temperature_2m&forecast_days=2&timezone=Asia%2FSeoul&timeformat=unixtime`;
  const r = await fetch(u); if (!r.ok) throw new Error("open-meteo " + r.status);
  const j = await r.json(); const T = (j.hourly && j.hourly.time) || [], V = (j.hourly && j.hourly.temperature_2m) || [];
  const now = Math.floor(Date.now() / 1000); let cur = null, min12 = null;
  for (let i = 0; i < T.length; i++) {
    if (T[i] <= now) cur = V[i];
    if (T[i] > now - 3600 && T[i] <= now + 12 * 3600 && V[i] != null) min12 = min12 == null ? V[i] : Math.min(min12, V[i]);
  }
  return { now: cur, min12 };
}
exports.leakFreeze = onSchedule(
  { schedule: "17 * * 1,2,3,11,12 *", region: REGION, timeZone: "Asia/Seoul" },
  async () => {
    const db = admin.database();
    const idx = (await db.ref("leakIndex").get()).val() || {};
    const now = Math.floor(Date.now() / 1000), cache = {};
    for (const [dev, v] of Object.entries(idx)) {
      const [mapS, stS, cfS] = await Promise.all([db.ref(`leak/${dev}/map/loc`).get(), db.ref(`leak/${dev}/st`).get(), db.ref(`leak/${dev}/cfg`).get()]);
      const loc = mapS.val(), st = stS.val() || {}, cf = cfS.val() || {};
      if (!loc || loc.lat == null || loc.lon == null || st.kind !== "v2") continue;
      const key = (+loc.lat).toFixed(2) + "," + (+loc.lon).toFixed(2);   // 같은 동네는 한 번만 물음
      try { cache[key] = cache[key] || await forecast((+loc.lat).toFixed(3), (+loc.lon).toFixed(3)); }
      catch (e) { console.error("예보 실패", dev, e.message); continue; }
      const wx = { ...cache[key], at: now };
      await db.ref(`leak/${dev}/wx`).set(wx);
      if (cf.freezeWarn === false) continue;
      const warnC = typeof cf.freezeWarnC === "number" ? cf.freezeWarnC : -8;
      const idleH = typeof cf.freezeIdleH === "number" ? cf.freezeIdleH : 6;
      const idle = !st.lastUse || now - st.lastUse >= idleH * 3600;
      const online = st.t && now - st.t < 90 * 60;
      if (wx.min12 != null && wx.min12 <= warnC && idle && !st.trickle && online && (!v.frzAt || now - v.frzAt > 12 * 3600)) {
        await db.ref(`leakIndex/${dev}/frzAt`).set(now);
        await db.ref(`leak/${dev}/alerts`).push({ type: "freeze_risk", t: now, info: wx.min12, learning: false });
      }
    }
  }
);

// ---------------- LK-2.1 파형 목록·정리 ----------------
exports.leakWfIndex = onValueCreated(
  { ref: "/leak/{dev}/wf/{key}", instance: INSTANCE, region: REGION },
  async (ev) => {
    const w = ev.data.val() || {};
    await admin.database().ref(`leakWf/${ev.params.dev}/${ev.params.key}`).set({
      t: w.t || 0, kind: w.kind || "", fs: w.fs || 0, n: w.n || 0, st: w.st || "", tc: w.tc == null ? null : w.tc, keep: false,
    });
  }
);
exports.leakWfClean = onSchedule(
  { schedule: "40 4 * * *", region: REGION, timeZone: "Asia/Seoul" },
  async () => {
    const db = admin.database();
    const all = (await db.ref("leakWf").get()).val() || {};
    const old = Math.floor(Date.now() / 1000) - 30 * 86400;
    for (const [dev, L] of Object.entries(all)) {
      const up = {};
      for (const [k, w] of Object.entries(L || {})) if (w && !w.keep && (w.t || 0) < old) { up[`leak/${dev}/wf/${k}`] = null; up[`leakWf/${dev}/${k}`] = null; }
      if (Object.keys(up).length) await db.ref().update(up);
    }
  }
);
// 출동 결과를 기록하면 그 알림 48시간 전 ~ 2시간 뒤 파형은 지우지 않음 (정답이 붙은 자료)
async function keepAround(db, dev, t) {
  const L = (await db.ref(`leakWf/${dev}`).orderByChild("t").startAt(t - 48 * 3600).endAt(t + 2 * 3600).get()).val() || {};
  const up = {}; for (const k of Object.keys(L)) up[`leakWf/${dev}/${k}/keep`] = true;
  if (Object.keys(up).length) await db.ref().update(up);
  return Object.keys(up).length;
}

// 관리 화면 창구: ?k=관리키&op=list | op=dev&dev=코드 | op=token(POST {token})
exports.leakAdmin = onRequest({ region: REGION, cors: ["https://cdh7657.github.io"] }, async (req, res) => {
  const db = admin.database();
  const key = (await db.ref("leakAdmin/key").get()).val();
  if (!key || String(req.query.k || "") !== String(key)) { res.status(403).json({ err: "key" }); return; }
  const op = req.query.op;
  if (op === "list") { res.json((await db.ref("leakIndex").get()).val() || {}); return; }
  if (op === "dev") {
    const dev = String(req.query.dev || "").replace(/[^A-Z0-9]/g, "");
    if (dev.length !== 10) { res.status(400).json({ err: "dev" }); return; }
    const [st, cfg, owner, al, hist, map, truth, wx, wf] = await Promise.all([
      db.ref(`leak/${dev}/st`).get(), db.ref(`leak/${dev}/cfg`).get(), db.ref(`leak/${dev}/owner`).get(),
      db.ref(`leak/${dev}/alerts`).orderByKey().limitToLast(20).get(),
      db.ref(`leak/${dev}/hist`).orderByKey().limitToLast(48).get(),
      db.ref(`leak/${dev}/map`).get(), db.ref(`leak/${dev}/truth`).get(), db.ref(`leak/${dev}/wx`).get(),
      db.ref(`leakWf/${dev}`).orderByKey().limitToLast(40).get(),
    ]);
    const A = al.val() || {}; for (const k of Object.keys(A)) if (A[k]) delete A[k].wave;  // 목록엔 파형 빼고
    res.json({ st: st.val(), cfg: cfg.val(), owner: owner.val(), alerts: A, hist: hist.val(), map: map.val(), truth: truth.val(), wx: wx.val(), wf: wf.val() }); return;
  }
  if (op === "wf") {   // 파형 하나 받기(분석용): &dev=코드&key=시각_종류
    const dev = String(req.query.dev || "").replace(/[^A-Z0-9]/g, ""), key = String(req.query.key || "").replace(/[^\w]/g, "");
    if (dev.length !== 10 || !key) { res.status(400).json({ err: "wf" }); return; }
    res.json((await db.ref(`leak/${dev}/wf/${key}`).get()).val()); return;
  }
  if (op === "truth" && req.method === "POST") {   // 출동 결과(정답): 알림 하나에 실제로 무엇이었는지
    const dev = String(req.query.dev || "").replace(/[^A-Z0-9]/g, ""), b = req.body || {};
    const aid = String(b.aid || "").replace(/[^\w-]/g, "");
    const RES = ["leak", "noleak", "use", "fixture", "unknown"], PIPE = ["PE", "PB", "XL", "동관", "강관", "스텐", "기타", ""];
    if (dev.length !== 10 || !aid || RES.indexOf(b.result) < 0) { res.status(400).json({ err: "truth" }); return; }
    const a = (await db.ref(`leak/${dev}/alerts/${aid}`).get()).val();
    if (!a) { res.status(404).json({ err: "alert" }); return; }
    const s = (v, n) => String(v == null ? "" : v).slice(0, n);
    const rec = {
      aid, type: a.type || "", alertT: a.t || 0, result: b.result,
      place: s(b.place, 40), where: s(b.where, 40), distM: typeof b.distM === "number" ? b.distM : null,
      pipe: PIPE.indexOf(b.pipe) >= 0 ? b.pipe : "기타", lpm: typeof b.lpm === "number" ? b.lpm : null,
      depth: s(b.depth, 20), memo: s(b.memo, 300), by: s(b.by, 20), at: Math.floor(Date.now() / 1000),
    };
    await db.ref(`leak/${dev}/truth/${aid}`).set(rec);
    await db.ref(`leak/${dev}/alerts/${aid}/truth`).set(rec.result);
    const kept = a.t ? await keepAround(db, dev, a.t) : 0;
    res.json({ ok: true, kept }); return;
  }
  if (op === "map" && req.method === "POST") {   // 설치 때 배관 지도
    const dev = String(req.query.dev || "").replace(/[^A-Z0-9]/g, ""), m = (req.body && req.body.map) || {};
    if (dev.length !== 10) { res.status(400).json({ err: "map" }); return; }
    const s = (v, n) => String(v == null ? "" : v).slice(0, n), f = (v) => (typeof v === "number" && isFinite(v) ? v : null);
    const map = {
      loc: (f(m.lat) != null && f(m.lon) != null) ? { lat: f(m.lat), lon: f(m.lon) } : null,
      mainPipe: s(m.mainPipe, 10), meterToHouseM: f(m.meterToHouseM), heater: s(m.heater, 20),
      fillBeforeValve: !!m.fillBeforeValve, tcPlace: s(m.tcPlace, 40), thPlace: s(m.thPlace, 40),
      branches: (Array.isArray(m.branches) ? m.branches : []).slice(0, 20).map((x) => ({
        name: s(x && x.name, 20), distM: f(x && x.distM), pipe: s(x && x.pipe, 10), fixtures: s(x && x.fixtures, 60), buried: !!(x && x.buried),
      })),
      memo: s(m.memo, 500), at: Math.floor(Date.now() / 1000),
    };
    await db.ref(`leak/${dev}/map`).set(map); res.json({ ok: true }); return;
  }
  if (op === "token" && req.method === "POST") {
    const t = String((req.body && req.body.token) || "");
    if (t.length < 20) { res.status(400).json({ err: "token" }); return; }
    let h = 0; for (let i = 0; i < t.length; i++) h = (h * 31 + t.charCodeAt(i)) | 0;
    await db.ref(`leakAdmin/tokens/t${(h >>> 0).toString(36)}${t.length}`).set(t);
    res.json({ ok: true }); return;
  }
  if (op === "cfg" && req.method === "POST") {  // 기준값 조정(riseBar, flowBar, flowMin, mode, learnUntil)
    const dev = String(req.query.dev || "").replace(/[^A-Z0-9]/g, "");
    const b = req.body || {}, up = {};
    ["riseBar", "flowBar", "flowMin", "learnUntil", "base",
     // v2
     "qMin", "burstLpm", "burstSec", "burstAckSec", "unexplSec", "contDay", "contNight", "awayL", "idleCloseSec",
     "holdSec", "holdDrop", "useDrop", "nightFrom", "nightTo", "autoProtect", "bigLpm", "ackWaitDay", "ackWaitNight",
     "openThrOpen", "openThrClosed", "pGain", "pOff", "pmax", "mbId", "mbReg", "mbFmt", "mbScale", "mbUnit",
     // LK-2.1
     "kMax", "kMinWin", "tUnstable", "unsureMax", "coldC", "coldSec", "flowPos", "heatSec", "heatTests", "heatDayHits", "splitMaxLpm", "coldLockedSec", "trickleLearnSec", "fixMaxL", "fixMinSec", "fixMaxSec", "fixMaxGap", "fixN", "fixJit", "trickleStopFrac", "trickleStopSec", "riseFreeze",
     "tSwap", "kReset", "wfValveDay", "wfSigDay", "snipAll", "evDay", "useIdleSec", "stEvery", "relockWarnSec", "heatOffSec", "heatOffT2", "heatRise", "hmOver", "mkTsRule", "mkThRise", "mkFreeze", "mkRelearn", "mkMode", "mkManSec", "mkManN7", "freezeWarnC", "freezeIdleH",
     // LK-2.2 전동볼밸브·J② 시험 일정
     "valveTimeoutMs", "valveRunMs", "valveSettleMs", "valveMa", "vFb", "vSwap", "vinMin", "vinDiv", "openCheckSec",
     "testEverySec", "testQuietSec", "qZero", "noTestSec", "fastDrop", "idleCloseAwaySec",
     // LK-2.3b 벤치판: 밸브 종류·릴레이 트리거, 유량 출처·펄스/L, 물 안 쓸 때 1초 기록
     "vType", "vActLow", "flowSrc", "flowPpl", "secLog", "secBatch",
     // 12/17 저녁: 무응답 큰 누수 잠금(고객 선택 0 안 고름·1 10분·2 30분·3 안 잠금), F2 보충수·온수, TS2·온도센서 고장
     "noAnsLock", "bigLeakLpm", "awayUseLock", "f2", "flow2Ppl", "mkMaxSec", "mkMaxL", "mkDiff", "mkLearnDays", "mkMinN", "mkAbsN", "mkMinL", "mkAbsL", "mkHidN",
     "hotSec", "hotFrac", "hotRise", "hotAbs", "sigResetMax", "leakFloor", "boilMaxP", "flatDrop", "flatSec", "obsMaxSec", "tsNeed", "tempFaultSec"].forEach((k) => { if (typeof b[k] === "number") up[k] = b[k]; });
    if (b.mode === "prv" || b.mode === "basic") up.mode = b.mode;
    ["ts1", "tsH", "ts2"].forEach((k) => { if (typeof b[k] === "string" && /^[0-9A-Fa-f]{16}$/.test(b[k])) up[k] = b[k].toUpperCase(); });   // 온도센서 역할별 주소
    if (typeof b.freezeWarn === "boolean") up.freezeWarn = b.freezeWarn;
    if (dev.length !== 10 || !Object.keys(up).length) { res.status(400).json({ err: "cfg" }); return; }
    await db.ref(`leak/${dev}/cfg`).update(up); res.json({ ok: true, up }); return;
  }
  res.status(400).json({ err: "op" });
});
