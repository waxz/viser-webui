"use strict";
// The SLAM viewer's panel: top bar (run, status, start / replay / stop), tabs Run / Performance / Loops / Map.
// Everything goes through vw.api (JSON) and vw.on (server-sent events); Python draws the 3D view.
const $ = (s) => document.querySelector(s);
const KINDS = { ok: ["#16a34a", "accepted"], degen: ["#0891b2", "corridor match"], held: ["#d97706", "held (big)"],
  big: ["#dc2626", "confirmed big"], nb: ["#9ca3af", "rejected: neighbourhood"], degen_big: ["#9333ea", "corridor: too big"] };
let S = null, runs = [], perf = null;
const fmt = (v, k = 0) => (v === null || v === undefined ? "–" : Number(v).toFixed(k));
const err = (e) => alert(e.message || e);

// ---- runs and the top bar ----------------------------------------------------------------------------------------
async function refreshRuns() {
  runs = await vw.api("/api/runs");
  const sel = $("#runsel"), cur = S && S.run;
  sel.innerHTML = runs.map((r) => `<option value="${r.id}">${r.status === "running" ? "● " : ""}${r.framework === "cartographer" ? "[carto] " : ""}${r.id}</option>`).join("");
  if (cur) sel.value = cur;
  controls();
}
function controls() {
  const cur = runs.find((r) => S && r.id === S.run), live = cur && cur.status === "running";
  const replaying = S && S.replay > 0 && !S.ended;
  $("#stopbtn").disabled = !(replaying || (live && !cur.external));
  $("#replaybtn").disabled = !cur;
  const st = $("#status");
  st.className = "vw-pill " + (replaying ? "info" : live ? "ok" : cur && cur.status === "failed" ? "bad" : "");
  st.textContent = replaying ? `replay ${S.replay}×` : live ? (S.perf && S.perf.target ? `live ${S.perf.target}×` : "live") : cur ? cur.status : "–";
  $("#modehint").textContent = cur && cur.realtime ? `real time ${cur.realtime}×` : "";
}
$("#runsel").onchange = (e) => vw.api("/api/open", { run: e.target.value }).catch(err);
$("#replaybtn").onclick = () => S && S.run && vw.api("/api/open", { run: S.run, speed: Number($("#speed").value) }).catch(err);
$("#stopbtn").onclick = () => vw.api("/api/stop", {}).then(refreshRuns, err);
$("#startbtn").onclick = async () => {
  const fw = vw.seg($("#fw"));
  const flags = [...$("#flags").querySelectorAll("input:checked")].map((i) => i.value);
  try {
    await vw.api("/api/start", { dataset: $("#ds").value, framework: fw, flags: fw === "ours" ? flags : [], params: {},
                                 label: $("#label").value || "run", segments: $("#segments").value.trim(),
                                 realtime: $("#rt").checked ? Number($("#rtspeed").value) : 0 });
    await refreshRuns();
    if ($("#rt").checked) vw.tab("perf");
  } catch (e) { err(e); }
};
$("#fw").addEventListener("change", () => { for (const i of $("#flags").querySelectorAll("input")) i.disabled = vw.seg($("#fw")) !== "ours"; });

// ---- state (twice a second) --------------------------------------------------------------------------------------
vw.on("state", (s) => {
  S = s; controls();
  const e = s.prog;
  if (e) {
    const done = e.t - s.t0, all = s.t1 - s.t0;
    $("#pbar").style.width = `${(100 * (e.i + 1) / s.n).toFixed(1)}%`;
    $("#pshort").textContent = `${(100 * (e.i + 1) / s.n).toFixed(0)}%`;
    $("#ptext").textContent = `${s.framework} · scan ${e.i + 1} / ${s.n} · log ${done.toFixed(0)} / ${all.toFixed(0)} s · ` +
      (s.replay ? `replay ${s.replay}×` : `running ${e.el.toFixed(0)} s`) + (s.ended ? " · end" : "") + ` · ${s.submaps} submaps`;
  }
  $("#nloops").textContent = s.loops;
  const st = s.stats, rows = [["keyframes", st.kf], ["submaps", st.submaps], ["loops accepted", st.loops], ["candidates searched", st.cands],
    ["rejected: score", st.rej_score], ["rejected: ambiguous", st.rej_ambiguous], ["corridor matches kept", st.degen_kept],
    ["big held", st.big_held], ["big confirmed", st.big_confirmed], ["big rejected (neighbourhood)", st.big_rej_nb],
    ["loop search s", st.loop_s], ["optimiser s", st.opt_s]];
  $("#stats").innerHTML = rows.filter((r) => r[1] !== undefined).map(([k, v]) => `<tr><td>${k}</td><td>${v}</td></tr>`).join("") || `<tr><td class="vw-hint">–</td></tr>`;
  const z = s.size, f = (v) => Number(v).toLocaleString("en-US", { maximumFractionDigits: 0 });
  $("#mapsize").innerHTML = !z ? "–" : `<b>${z.w.toFixed(1)} × ${z.h.toFixed(1)} m</b> (axis-aligned) · ${f(z.w * z.h)} m²<br>` +
    `smallest rectangle ${z.ow.toFixed(1)} × ${z.oh.toFixed(1)} m (rotated ${z.oa}°)<br>explored ≈ <b>${f(z.explored)} m²</b> · path ${f(z.path)} m`;
  for (const i of $("#legend").querySelectorAll("input")) i.checked = !!s.display.show[i.dataset.k];
  const p = s.perf;
  if (p) {
    const over = p.cyc_max_ms > p.budget_ms, cls = (bad, warn) => (bad ? "bad" : warn ? "warn" : "ok");
    const sp = p.target ? p.speed / p.target : null;
    $("#perfnow").innerHTML =
      `<span class="vw-pill ${cls(p.cyc_ms > p.budget_ms, over)}" title="mean / worst cycle time per scan">cycle ${p.cyc_ms.toFixed(1)} / ${p.cyc_max_ms.toFixed(0)} ms</span>` +
      `<span class="vw-pill" title="the time to the next scan at this speed">budget ${p.budget_ms.toFixed(0)} ms</span>` +
      `<span class="vw-pill ${p.target ? cls(sp < 0.8, sp < 0.98) : "info"}" title="log seconds per wall second">speed ${p.speed.toFixed(1)}×${p.target ? ` of ${p.target}×` : " (free running)"}</span>` +
      (p.target ? `<span class="vw-pill ${cls(p.lag_s > 2, p.lag_s > 0.3)}" title="how far behind the sensor">lag ${p.lag_s.toFixed(2)} s</span>` : "") +
      `<span class="vw-pill" title="windows whose worst scan took longer than the budget">over budget ${p.over} / ${p.windows}</span>`;
  }
});

// ---- performance plots -------------------------------------------------------------------------------------------
function drawPerf() {
  if (!perf || !$("#tab-perf").classList.contains("on")) return;
  const t = perf.t;
  vw.plot($("#pl-cyc"), [{ name: "mean", color: "#257de0", xs: t, ys: perf.cyc }, { name: "worst", color: "#dc2626", xs: t, ys: perf.cmax, width: 1 },
    { name: "budget", color: "#16a34a", xs: t, ys: perf.budget, dash: [4, 3] }], { ylog: $("#cyclog").checked, xlabel: "log s" });
  vw.plot($("#pl-speed"), [{ name: "achieved", color: "#257de0", xs: t, ys: perf.speed }],
    { ymin: 0, hline: perf.target ? [{ y: perf.target, color: "#16a34a", label: `target ${perf.target}×` }] : [], xlabel: "log s" });
  vw.plot($("#pl-lag"), [{ name: "lag", color: "#d97706", xs: t, ys: perf.lag }], { ymin: 0, xlabel: "log s" });
}
vw.on("perf", (p) => { perf = p; drawPerf(); });
vw.onTab((name) => { if (name === "perf") requestAnimationFrame(drawPerf); });
$("#cyclog").onchange = drawPerf;
addEventListener("resize", drawPerf);

// ---- loops -------------------------------------------------------------------------------------------------------
$("#legend").innerHTML = Object.entries(KINDS).map(([k, [c, lab]]) => `<label class="vw-switch"><input type="checkbox" data-k="${k}"><i class="vw-dot" style="background:${c}"></i>${lab}</label>`).join("");
for (const i of $("#legend").querySelectorAll("input")) i.onchange = () => vw.api("/api/display", { show: { [i.dataset.k]: i.checked } }).catch(err);
vw.on("loops", (rows) => {
  $("#looptab tbody").innerHTML = rows.map((L) => `<tr data-n="${L.n}" class="${S && L.n === S.sel ? "sel" : ""}"><td class="l"><i class="vw-dot" style="background:${(KINDS[L.k] || ["#000"])[0]}"></i>${L.k}</td>` +
    `<td class="l">${L.src}</td><td>${L.i ?? "–"}</td><td>${fmt(L.t)}</td><td>${fmt(L.cm)}</td><td>${fmt(L.dth, 1)}</td></tr>`).join("") ||
    `<tr><td class="l vw-hint" colspan="6">no loop events</td></tr>`;
  for (const tr of $("#looptab tbody").querySelectorAll("tr[data-n]")) tr.onclick = () => vw.api("/api/select", { n: Number(tr.dataset.n) }).catch(err);
});

// ---- map ---------------------------------------------------------------------------------------------------------
$("#views").addEventListener("change", () => vw.api("/api/view", { view: vw.seg($("#views")) }).catch(err));
$("#colour").addEventListener("change", () => vw.api("/api/display", { colour: vw.seg($("#colour")) }).catch(err));
$("#psize").onchange = (e) => vw.api("/api/display", { point_size: Number(e.target.value) }).catch(err);
$("#twidth").onchange = (e) => vw.api("/api/display", { traj_width: Number(e.target.value) }).catch(err);
$("#showscan").onchange = (e) => vw.api("/api/display", { scan: e.target.checked }).catch(err);
$("#scorebtn").onclick = async () => {
  try {
    const s = await vw.api("/api/score"), r = s.relations, gt = s.ground_truth;
    $("#score").innerHTML = (r ? `relations <b>${r.mean_cm.toFixed(1)} cm</b>, ${r.mean_deg.toFixed(2)}° · revisits within 1 m ${r.revisits_within_1m_pct.toFixed(1)}%` : "") +
      (gt ? ` ATE <b>${gt.ate_rigid_cm_rmse.toFixed(1)} cm</b>` : "");
  } catch (e) { $("#score").textContent = e.message; }
};

(async function init() {
  const ds = await vw.api("/api/datasets");
  $("#ds").innerHTML = ds.map((d) => `<option>${d.name}</option>`).join("");
  S = await vw.api("/api/state");
  try { perf = await vw.api("/api/perf"); } catch { /* none yet */ }
  await refreshRuns();
  setInterval(refreshRuns, 5000);
})();
