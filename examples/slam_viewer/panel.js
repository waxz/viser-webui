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
let records = [];
async function refreshRuns() {
  [runs, records] = await Promise.all([vw.api("/api/runs"), vw.api("/api/records").catch(() => [])]);
  const sel = $("#runsel"), cur = S && S.run;
  sel.innerHTML = runs.map((r) => `<option value="${r.id}">${r.status === "running" ? "● " : ""}${r.framework === "cartographer" ? "[carto] " : ""}${r.matcher && r.matcher !== "ct" ? "[" + r.matcher + "] " : ""}${r.id}</option>`).join("") +
    (cur && cur.startsWith("record:") ? `<option value="${cur}">${cur}</option>` : "");
  if (cur) sel.value = cur;
  // the replay tab: runs and records
  const src = $("#rpsrc"), keep = src.value;
  src.innerHTML = `<optgroup label="runs">${runs.filter((r) => r.status !== "running").map((r) => `<option value="run:${r.id}">${r.id}</option>`).join("")}</optgroup>` +
    `<optgroup label="records">${records.map((r) => `<option value="rec:${r.name}">${r.name}</option>`).join("")}</optgroup>`;
  if (keep) src.value = keep; else if (cur && !cur.startsWith("record:")) src.value = "run:" + cur;
  $("#rectab tbody").innerHTML = records.map((r) => `<tr><td class="l" style="white-space: nowrap"><button class="vw-btn small" data-rp="${r.name}" title="replay">&#9654;</button> ` +
    `<a class="vw-btn small" href="/api/record/download?name=${encodeURIComponent(r.name)}" download title="download">&#8681;</a></td>` +
    `<td class="l" style="white-space: normal">${r.name.replace(".rec.jsonl.gz", "")}<div class="vw-hint">${r.created} · ${(r.bytes / 1e6).toFixed(1)} MB</div></td></tr>`).join("") ||
    `<tr><td class="l vw-hint" colspan="3">no records yet: export a finished run</td></tr>`;
  for (const b of $("#rectab").querySelectorAll("[data-rp]")) b.onclick = () => replay("rec:" + b.dataset.rp);
  controls();
}
function controls() {
  const cur = runs.find((r) => S && r.id === S.run), live = cur && cur.status === "running";
  const replaying = S && S.replay > 0 && !S.ended;
  $("#stopbtn").disabled = !(live && !cur.external);
  $("#rppause").disabled = $("#rpstop").disabled = !replaying;
  $("#rppause").innerHTML = S && S.paused ? "&#9654; Resume" : "&#10074;&#10074; Pause";
  const st = $("#status");
  st.className = "vw-pill " + (replaying ? "info" : live ? "ok" : cur && cur.status === "failed" ? "bad" : "");
  st.textContent = replaying ? `replay ${S.replay}×${S.paused ? " (paused)" : ""}` :
    live ? `live ${cur.realtime ? cur.realtime + "× " + (cur.frames || "") : "max"}` : cur ? cur.status : S && S.run ? "record" : "–";
  $("#framesrow").style.opacity = Number($("#speed").value) > 0 ? 1 : 0.45;
}
$("#runsel").onchange = (e) => vw.api("/api/open", { run: e.target.value }).catch(err);
$("#speed").onchange = controls;
$("#stopbtn").onclick = () => vw.api("/api/stop", {}).then(refreshRuns, err);
$("#startbtn").onclick = async () => {
  const fw = vw.seg($("#fw"));
  const flags = [...$("#flags").querySelectorAll("input:checked")].map((i) => i.value);
  try {
    await vw.api("/api/start", { dataset: $("#ds").value, framework: fw, flags: fw === "ours" ? flags : [], params: {},
                                 matcher: $("#matcher").value, solver: $("#solver").value,
                                 detectors: [...$("#detectors").querySelectorAll("input:checked")].map((i) => i.value),
                                 label: $("#label").value || "run", segments: $("#segments").value.trim(),
                                 realtime: Number($("#speed").value), frames: vw.seg($("#frames")) });
    await refreshRuns();
  } catch (e) { err(e); }
};
$("#fw").addEventListener("change", () => {
  const ours = vw.seg($("#fw")) === "ours";
  for (const i of $("#flags").querySelectorAll("input")) i.disabled = !ours;
  $("#matcher").disabled = !ours;
  $("#solver").disabled = !ours;
  for (const i of $("#detectors").querySelectorAll("input")) i.disabled = !ours;
});
let MATCHERS = [];
async function loadMatchers() {
  MATCHERS = await vw.api("/api/matchers");
  $("#matcher").innerHTML = MATCHERS.map((m) => `<option value="${m.name}" ${m.available ? "" : "disabled"}>${m.name}${m.available ? "" : " (not built)"}</option>`).join("");
  aboutMatcher();
}
function aboutMatcher() {
  const m = MATCHERS.find((x) => x.name === $("#matcher").value);
  $("#matcherabout").textContent = m ? m.about : "";
}
$("#matcher").onchange = aboutMatcher;
loadMatchers().catch(err);
const DET_ABOUT = { radius: "submap origins within the uncertainty-scaled radius", overlap: "the trajectory or the scan on a submap's footprint",
  place: "corners and intersections matched by a polar descriptor", sc: "Scan Context: ring-key retrieval, sector-shift cosine distance" };
async function loadBackends() {
  const b = await vw.api("/api/backends");
  $("#solver").innerHTML = b.solvers.map((s) => `<option value="${s.name}" title="${s.about}" ${s.available ? "" : "disabled"}>${s.name}${s.available ? "" : " (not built)"}</option>`).join("");
  $("#detectors").innerHTML = b.detectors.map((d) => `<label class="vw-switch" title="${DET_ABOUT[d] || d}"><input type="checkbox" value="${d}" ${d === "sc" ? "" : "checked"}> ${d}</label>`).join(" ");
}
loadBackends().catch(err);

// ---- replay ------------------------------------------------------------------------------------------------------
function replay(src) {
  const speed = Number($("#rpspeed").value), [kind, name] = [src.slice(0, 3), src.slice(4)];
  return vw.api("/api/replay", kind === "rec" ? { record: name, speed } : { run: name, speed }).then(refreshRuns, err);
}
$("#rpplay").onclick = () => $("#rpsrc").value && replay($("#rpsrc").value);
$("#rppause").onclick = () => vw.api("/api/replay/pause", { on: !(S && S.paused) }).catch(err);
$("#rpstop").onclick = () => vw.api("/api/replay/stop", {}).catch(err);
$("#rpspeed").onchange = () => { if (S && S.replay > 0 && !S.ended) vw.api("/api/replay/speed", { speed: Number($("#rpspeed").value) }).catch(err); };
$("#rpexport").onclick = async () => {
  try {
    const r = await vw.api("/api/record/export", { run: S && S.run });
    $("#rpexported").textContent = `${r.name} · ${(r.bytes / 1e6).toFixed(1)} MB`;
    refreshRuns();
  } catch (e) { err(e); }
};

// ---- state (twice a second) --------------------------------------------------------------------------------------
vw.on("state", (s) => {
  S = s; controls();
  if (s.replay > 0) {
    const all = s.t1 - s.t0, at = s.replay_t || 0;
    $("#rpbar").style.width = `${(100 * at / Math.max(all, 1e-6)).toFixed(1)}%`;
    $("#rptext").textContent = `${s.run} · log ${at.toFixed(0)} / ${all.toFixed(0)} s · ${s.replay}×` + (s.paused ? " · paused" : "") + (s.ended ? " · end" : "");
  }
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
$("#showfree").onchange = (e) => vw.api("/api/display", { free: e.target.checked }).catch(err);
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
