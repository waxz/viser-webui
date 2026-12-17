"use strict";
// The SLAM viewer's panel: top bar (run, status, start / replay / stop), tabs Run / Performance / Loops / Map.
// Everything goes through vw.api (JSON) and vw.on (server-sent events); Python draws the 3D view.
const $ = (s) => document.querySelector(s);
const KINDS = { ok: ["#16a34a", "accepted"], degen: ["#0891b2", "corridor match"], held: ["#d97706", "held (big)"],
  big: ["#dc2626", "confirmed big"], nb: ["#9ca3af", "rejected: neighbourhood"], degen_big: ["#9333ea", "corridor: too big"] };
let S = null, runs = [];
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
  st.textContent = replaying ? `replay ${S.replay}×` : live ? `live ${cur.realtime ? cur.realtime + "×" : "max"}` : cur ? cur.status : "–";
}
$("#runsel").onchange = (e) => vw.api("/api/open", { run: e.target.value }).catch(err);
// one speed for both: a new run's real-time speed (0: as fast as it goes) and a replay's pace (max: 1000x)
$("#replaybtn").onclick = () => S && S.run && vw.api("/api/open", { run: S.run, speed: Number($("#speed").value) || 1000 }).catch(err);
$("#stopbtn").onclick = () => vw.api("/api/stop", {}).then(refreshRuns, err);
$("#startbtn").onclick = async () => {
  const fw = vw.seg($("#fw"));
  const flags = [...$("#flags").querySelectorAll("input:checked")].map((i) => i.value);
  try {
    await vw.api("/api/start", { dataset: $("#ds").value, framework: fw, flags: fw === "ours" ? flags : [], params: {},
                                 label: $("#label").value || "run", segments: $("#segments").value.trim(),
                                 realtime: Number($("#speed").value) });
    await refreshRuns();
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
});


// ---- loops -------------------------------------------------------------------------------------------------------
$("#legend").innerHTML = Object.entries(KINDS).map(([k, [c, lab]]) => `<label class="vw-switch"><input type="checkbox" data-k="${k}"><i class="vw-dot" style="background:${c}"></i>${lab}</label>`).join("");
for (const i of $("#legend").querySelectorAll("input")) i.onchange = () => vw.api("/api/display", { show: { [i.dataset.k]: i.checked } }).catch(err);
let evRows = [], edState = null;
function renderEvents() {
  const f = vw.seg($("#evfilter")), rows = evRows.filter((L) => f === "all" || (f === "graph" ? L.graph : L.graph === false)).slice(0, 500);
  const sel = edState && edState.slots ? [edState.slots.A, edState.slots.B].filter((x) => x && x.kind === "event").map((x) => x.n) : [];
  $("#looptab tbody").innerHTML = rows.map((L) => `<tr data-n="${L.n}" class="${sel.includes(L.n) ? "sel" : ""}"><td class="l"><i class="vw-dot" style="background:${(KINDS[L.k] || ["#000"])[0]}"></i>${L.k}</td>` +
    `<td class="l">${L.src}</td><td>${L.i ?? "–"}</td><td>${fmt(L.t)}</td><td>${fmt(L.cm)}</td><td>${fmt(L.dth, 1)}</td>` +
    `<td>${L.graph === undefined ? "" : L.graph ? "✓" : "·"}</td></tr>`).join("") || `<tr><td class="l vw-hint" colspan="7">no loop events</td></tr>`;
  for (const tr of $("#looptab tbody").querySelectorAll("tr[data-n]")) tr.onclick = (e) => {
    const n = Number(tr.dataset.n);
    vw.api("/api/select", { n }).catch(() => {});
    vw.api("/api/edit/pick", { n, slot: e.shiftKey ? "B" : "A" }).catch(() => {});
  };
}
async function loadEvents() { try { evRows = await vw.api("/api/edit/events"); renderEvents(); } catch { /* none */ } }
vw.on("loops", loadEvents);
$("#evfilter").addEventListener("change", renderEvents);

// ---- the loop editor ---------------------------------------------------------------------------------------------
const slotText = (s) => !s ? "–" : s.kind === "event" ? `event ${s.n} · ${s.k} · scan ${s.i ?? "–"} · submap ${s.sm ?? "–"}` : `submap ${s.sm} (${s.x.toFixed(1)}, ${s.y.toFixed(1)})`;
const scoreText = (s) => !s ? "–" : `${s.mean_cm.toFixed(2)} cm, ${s.mean_deg.toFixed(2)}°` + (s.revisit_cm !== null ? ` · revisits ${s.revisit_cm.toFixed(1)} cm` : "") + ` · ${s.n} relations`;
function renderEditor(st) {
  edState = st;
  $("#edstat").textContent = st.loaded ? `${st.keyframes} keyframes · ${st.loop_edges} loop edges · ${st.manual.length} edits` : "the graph of a finished run";
  vw.seg($("#edmode"), st.mode);
  $("#slotA").textContent = slotText(st.slots && st.slots.A); $("#slotB").textContent = slotText(st.slots && st.slots.B);
  $("#edundo").disabled = !st.loaded || !st.undo; $("#edredo").disabled = !st.loaded || !st.redo;
  for (const id of ["#edaccept", "#edreject", "#edpair", "#edalign", "#edadd", "#edexport"]) $(id).disabled = !st.loaded;
  if (st.loaded) $("#edauto").checked = st.auto;
  $("#edicp").textContent = st.icp ? `ICP: ${st.icp.n} matches, ${(100 * st.icp.inliers).toFixed(0)} % inliers, rms ${(100 * st.icp.rms).toFixed(1)} cm` + (st.icp.corridor < 0.1 ? " · corridor (along-axis dropped)" : "") : "";
  $("#edscore").innerHTML = st.loaded ? `score: run <b>${scoreText(st.score0)}</b>` + (st.score1 ? ` → edited <b>${scoreText(st.score1)}</b>` : "") : "";
  $("#edmanual").innerHTML = st.loaded && st.manual.length ? "edits: " + st.manual.map((m) => m.note).join("; ") : "";
  renderEvents();
}
vw.on("editor", renderEditor);
const ed = (path, body = {}) => vw.api(path, body).then((r) => { if (r && r.optimised !== undefined) loadEvents(); return r; }).catch(err);
$("#edload").onclick = () => ed("/api/edit/load").then(loadEvents);
$("#edundo").onclick = () => ed("/api/edit/undo"); $("#edredo").onclick = () => ed("/api/edit/redo");
$("#edauto").onchange = (e) => ed("/api/edit/auto", { on: e.target.checked });
$("#edexport").onclick = () => ed("/api/edit/export");
$("#edmode").addEventListener("change", () => ed("/api/edit/mode", { mode: vw.seg($("#edmode")) }));
$("#edclear").onclick = () => ed("/api/edit/clear");
$("#edaccept").onclick = () => ed("/api/edit/accept", { slot: "A" });
$("#edreject").onclick = () => ed("/api/edit/reject", { slot: "A" });
$("#edpair").onclick = () => ed("/api/edit/pair");
for (const b of document.querySelectorAll("[data-n]")) if (b.tagName === "BUTTON") b.onclick = () => {
  const [dx, dy, dth] = b.dataset.n.split(",").map(Number);
  ed("/api/edit/nudge", { dx, dy, dth_deg: dth });
};
$("#edalign").onclick = () => ed("/api/edit/align");
$("#edadd").onclick = () => ed("/api/edit/add");
vw.on("vw-toast", (t) => { $("#edicp").textContent = t.text; });

// ---- map ---------------------------------------------------------------------------------------------------------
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

// the library's widgets: viewpoints and cycle time / budget in the top bar, the performance panel in its tab
vw.views($("#views"));
vw.perfBadge($("#perfbadge"));
vw.perfPanel($("#perfpanel"));

(async function init() {
  const ds = await vw.api("/api/datasets");
  $("#ds").innerHTML = ds.map((d) => `<option>${d.name}</option>`).join("");
  S = await vw.api("/api/state");
  await refreshRuns();
  setInterval(refreshRuns, 5000);
  try { renderEditor(await vw.api("/api/edit/status")); } catch { /* none */ }
  loadEvents();
})();
