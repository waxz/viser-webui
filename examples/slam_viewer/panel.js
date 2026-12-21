"use strict";
// The SLAM viewer's panel: top bar (run, status, start / replay / stop), tabs Run / Performance / Loops / Map.
// Everything goes through vw.api (JSON) and vw.on (server-sent events); Python draws the 3D view.
const $ = (s) => document.querySelector(s);
const KINDS = { ok: ["#16a34a", "accepted"], degen: ["#0891b2", "corridor match"], held: ["#d97706", "held (big)"],
  big: ["#dc2626", "confirmed big"], nb: ["#9ca3af", "rejected (nb)"], degen_big: ["#9333ea", "corridor, too big"],
  expired: ["#d1d5db", "expired"] };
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
  if (vw.seg($("#srckind")) === "rec") fillSources();
  controls();
}
function controls() {
  const cur = runs.find((r) => S && r.id === S.run), live = cur && cur.status === "running";
  const replaying = S && S.replay > 0 && !S.ended;
  $("#stopbtn").disabled = !(live && !cur.external);
  $("#rppause").disabled = $("#rpstop").disabled = !replaying;
  $("#startbtn").disabled = vw.seg($("#srckind")) === "rec";
  $("#rppause").innerHTML = S && S.paused ? "&#9654; Resume" : "&#10074;&#10074; Pause";
  const st = $("#status");
  st.className = "vw-pill " + (replaying ? "info" : live ? "ok" : cur && cur.status === "failed" ? "bad" : "");
  st.textContent = replaying ? `replay ${S.replay}×${S.paused ? " (paused)" : ""}` :
    live ? `live ${cur.realtime ? cur.realtime + "× " + (cur.frames || "") : "max"}` : cur ? cur.status : S && S.run ? "record" : "–";
  $("#frames").style.opacity = Number($("#speed").value) > 0 ? 1 : 0.45;
}
$("#runsel").onchange = (e) => vw.api("/api/open", { run: e.target.value }).catch(err);
$("#speed").onchange = controls;
$("#stopbtn").onclick = () => vw.api("/api/stop", {}).then(refreshRuns, err);
$("#startbtn").onclick = async () => {
  const fw = vw.seg($("#fw"));
  const flags = [...$("#flags").querySelectorAll("input:checked")].map((i) => i.value);
  try {
    await vw.api("/api/start", { dataset: $("#srcsel").value, framework: fw, flags: fw === "ours" ? flags : [],
                                 params: fw === "ours" ? { g_sig_turn: 0.03 } : {},  // the benchmark's setting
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

// ---- sources: a log or a simulation (SLAM runs on it), a record (its events replay) --------------------------------
let SRC = { logs: [], sims: [], records: [] };
async function loadSources() { SRC = await vw.api("/api/sources"); records = SRC.records; fillSources(); }
function fillSources() {
  const kind = vw.seg($("#srckind")), sel = $("#srcsel"), keep = sel.dataset[kind] || sel.value;
  if (kind === "log") sel.innerHTML = SRC.logs.map((d) => `<option value="${d.name}">${d.name}</option>`).join("");
  else if (kind === "sim") sel.innerHTML = SRC.sims.map((d) => `<option value="${d.name}">${d.name.replace(/^sim:/, "")}</option>`).join("") ||
    `<option value="" disabled>none yet: generate one in the Simulator tab</option>`;
  else sel.innerHTML = `<optgroup label="runs">${runs.filter((r) => r.status !== "running").map((r) => `<option value="run:${r.id}">${r.id}</option>`).join("")}</optgroup>` +
    `<optgroup label="exported records">${(SRC.records || []).map((r) => `<option value="rec:${r.name}">${r.name.replace(".rec.jsonl.gz", "")}</option>`).join("")}</optgroup>`;
  if (keep && [...sel.options].some((o) => o.value === keep)) sel.value = keep;
  $("#slamcard").style.display = kind === "rec" ? "none" : "";
  $("#replaycard").style.display = kind === "rec" ? "" : "none";
  aboutSource();
  controls();
}
function aboutSource() {
  const kind = vw.seg($("#srckind")), v = $("#srcsel").value;
  $("#srcsel").dataset[kind] = v;
  let t = "";
  if (kind === "log") { const d = SRC.logs.find((x) => x.name === v); t = d ? (d.relations ? "scored on its relations (Kümmerle et al.)" : d.gt ? "scored on its ground truth" : "no reference") : ""; }
  else if (kind === "sim") { const d = SRC.sims.find((x) => x.name === v), m = d && d.meta;
    t = m && m.env ? `environment ${m.env} · ${m.scans} scans · ${m.path_m} m in ${m.duration_s} s · ground truth and true walls` : d ? "ground truth" : ""; }
  else { const r = (SRC.records || []).find((x) => "rec:" + x.name === v); t = r ? `exported ${r.created} · ${(r.bytes / 1e6).toFixed(1)} MB` : v ? "a finished run's events" : ""; }
  $("#srcabout").textContent = t;
}
$("#srckind").addEventListener("change", fillSources);
$("#srcsel").onchange = aboutSource;

// ---- replay ------------------------------------------------------------------------------------------------------
function replay(src) {
  const speed = Number($("#rpspeed").value), [kind, name] = [src.slice(0, 3), src.slice(4)];
  return vw.api("/api/replay", kind === "rec" ? { record: name, speed } : { run: name, speed }).then(refreshRuns, err);
}
$("#rpplay").onclick = () => $("#srcsel").value && replay($("#srcsel").value);
$("#rppause").onclick = () => vw.api("/api/replay/pause", { on: !(S && S.paused) }).catch(err);
$("#rpstop").onclick = () => vw.api("/api/replay/stop", {}).catch(err);
$("#rpspeed").onchange = () => { if (S && S.replay > 0 && !S.ended) vw.api("/api/replay/speed", { speed: Number($("#rpspeed").value) }).catch(err); };
$("#rpexport").onclick = async () => {
  try {
    const r = await vw.api("/api/record/export", { run: S && S.run });
    $("#rpexported").textContent = `${r.name} · ${(r.bytes / 1e6).toFixed(1)} MB`;
    loadSources();
  } catch (e) { err(e); }
};

// ---- state (twice a second) --------------------------------------------------------------------------------------
let lastGpuKey = "";
vw.on("state", (s) => {
  S = s; controls();
  $("#gtnote").textContent = s.run && !s.has_gt ? "(none for this dataset)" : "";
  const ck = JSON.stringify(s.cad || null);
  if (ck !== lastCadKey) { lastCadKey = ck; renderCad(); }
  const gk = JSON.stringify(s.gpu || null);
  if (gk !== lastGpuKey) { lastGpuKey = gk; renderGpuCompare(); }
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
const KIND_TIP = { ok: "accepted loop closures", degen: "corridor matches (constrained across the corridor only)",
  held: "big corrections waiting for a second match that agrees", big: "big corrections confirmed by a second match",
  nb: "rejected: inconsistent with the neighbourhood", degen_big: "corridor matches whose correction was too big",
  expired: "held big candidates never confirmed (drawn grey)" };
$("#legend").innerHTML = Object.entries(KINDS).map(([k, [c, lab]]) => `<label class="vw-switch" title="${KIND_TIP[k] || lab}"><input type="checkbox" data-k="${k}"><i class="vw-dot" style="background:${c}"></i>${lab}</label>`).join("");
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
$("#showgt").onchange = (e) => vw.api("/api/display", { gt: e.target.checked }).catch(err);
$("#showfree").onchange = (e) => vw.api("/api/display", { free: e.target.checked }).catch(err);
const WALL_ROWS = [["segments", "lines"], ["arcs", "arcs"], ["arc_centre_err_cm", "arc centre error (cm)"], ["arc_radius_err_cm", "arc radius error (cm)"],
  ["ridge_noise_cm", "map noise (cm)"], ["length_m", "length (m)"], ["coverage_pct", "true walls found (%)"],
  ["precision_pct", "on true walls (%)"], ["on_clutter_pct", "on obstacles (%)"], ["spurious_pct", "on nothing (%)"],
  ["offset_cm_mean", "offset from the true wall (cm)"], ["angle_err_deg_mean", "angle error (°)"],
  ["thickness_median_cm", "wall thickness, median (cm)"], ["thick_over_8cm_pct", "doubled (> 8 cm thick, % of length)"],
  ["axis_aligned_pct", "on the dominant axes (%)"]];
$("#wallsbtn").onclick = async () => {
  $("#wallmetrics").innerHTML = `<tr><td class="vw-hint">extracting…</td></tr>`;
  try {
    const r = await vw.api("/api/walls", { snap: $("#wallsnap").checked, mode: vw.seg($("#wallmode")) }), m = r.metrics || {};
    $("#wallmetrics").innerHTML = WALL_ROWS.filter(([k]) => m[k] !== undefined && m[k] !== null).map(([k, lab]) => `<tr><td>${lab}</td><td>${m[k]}</td></tr>`).join("") +
      `<tr><td>dominant directions (°)</td><td>${(r.directions_deg || []).join(", ")}</td></tr>` +
      (r.arcs || []).map((a, i) => `<tr><td>arc ${i + 1}</td><td>r ${a.r.toFixed(2)} m · ${(a.a1 - a.a0).toFixed(0)}° · centre (${a.c[0].toFixed(2)}, ${a.c[1].toFixed(2)})</td></tr>`).join("");
  } catch (e) { $("#wallmetrics").innerHTML = `<tr><td class="vw-hint">${e.message}</td></tr>`; }
};
$("#showwalls").onchange = (e) => vw.api("/api/display", { walls: e.target.checked }).catch(err);
$("#showtrue").onchange = (e) => vw.api("/api/display", { true_walls: e.target.checked }).catch(err);

// ---- simulator ---------------------------------------------------------------------------------------------------
const SIM_FIELDS = {
  lidar: [["fov_deg", "field of view (°)"], ["beams", "beams"], ["range", "range (m)"], ["sigma", "range noise σ (m)"], ["rate_hz", "scan rate (Hz)"],
    ["sweep", "sweep time (× period)"], ["dropout", "lost beams (fraction)"], ["outlier", "random returns (fraction)"]],
  robot: [["speed", "speed (m/s)"], ["turn_rate_deg", "turn rate (°/s)"], ["start_heading_deg", "start heading (°, empty: to the route)"]],
  odom: [["sigma_trans", "σ translation (m/√m)"], ["sigma_rot", "σ heading per turn (rad/√rad)"], ["sigma_rot_per_m", "σ heading per distance (rad/√m)"],
    ["scale_error", "scale error"], ["gyro_bias_deg_s", "heading bias (°/s)"], ["jitter_ms", "timing jitter (ms)"], ["freeze_prob", "freeze probability (per scan)"]],
};
let ENVS = [], UPLOADED = null;
async function loadSim() {
  const [envs, def] = await Promise.all([vw.api("/api/sim/envs"), vw.api("/api/sim/defaults")]);
  ENVS = envs;
  const keep = $("#simenv").value;
  $("#simenv").innerHTML = envs.map((e) => `<option value="${e.name}">${e.name}${e.saved ? " (saved)" : ""}</option>`).join("");
  if (keep && envs.some((e) => e.name === keep)) $("#simenv").value = keep;
  aboutEnv();
  for (const [sec, rows] of Object.entries(SIM_FIELDS)) {
    const tb = $("#sim" + sec);
    if (tb.dataset.built) continue;
    tb.innerHTML = rows.map(([k, lab]) => `<tr><td>${lab}</td><td><input type="number" step="any" data-sec="${sec}" data-k="${k}" value="${def[sec][k] ?? ""}" style="width: 90px"></td></tr>`).join("");
    tb.dataset.built = 1;
  }
}
function aboutEnv() {
  const e = ENVS.find((x) => x.name === $("#simenv").value);
  $("#simenvabout").textContent = e ? `${e.about || ""} · ${e.walls} walls, ${e.obstacles} obstacle edges, ${e.route} route points` + (e.size ? ` · ${e.size[0]} × ${e.size[1]} m` : "") : "";
}
$("#simenv").onchange = () => { aboutEnv(); vw.api("/api/sim/preview", { name: $("#simenv").value }).catch(err); };
$("#simprev").onclick = () => vw.api("/api/sim/preview", { name: $("#simenv").value }).catch(err);
$("#simclear").onclick = () => vw.api("/api/sim/preview", {}).catch(err);
$("#simupload").onchange = async (ev) => {
  const f = ev.target.files[0];
  if (!f) return;
  try {
    UPLOADED = JSON.parse(await f.text());
    $("#simsavename").value = (UPLOADED.name || f.name.replace(/\.json$/, "")).replace(/[^A-Za-z0-9_.-]/g, "_");
    await vw.api("/api/sim/preview", { env: UPLOADED });
  } catch (e) { UPLOADED = null; err(e); }
};
$("#simsave").onclick = async () => {
  if (!UPLOADED) return err("choose a JSON file first");
  try {
    const r = await vw.api("/api/sim/env", { name: $("#simsavename").value, env: UPLOADED });
    await loadSim(); $("#simenv").value = r.name; aboutEnv();
  } catch (e) { err(e); }
};
let simPoll = null;
async function refreshJobs() {
  const jobs = await vw.api("/api/sim/jobs");
  $("#simjobs tbody").innerHTML = jobs.map((j) => `<tr><td class="l">${j.name}<div class="vw-hint">${j.env} · ${j.status}` +
    (j.status === "done" && j.meta.scans ? ` · ${j.meta.scans} scans, ${j.meta.path_m} m` : j.status === "running" ? ` · ${j.seconds} s` : "") +
    (j.error ? ` · ${j.error.slice(-120)}` : "") + `</div></td><td>` +
    (j.status === "done" ? `<button class="vw-btn small" data-use="${j.dataset}">Run SLAM on it</button>` : "") + `</td></tr>`).join("");
  for (const b of $("#simjobs").querySelectorAll("[data-use]")) b.onclick = async () => {
    await loadSources(); vw.seg($("#srckind"), "sim"); fillSources(); $("#srcsel").value = b.dataset.use; aboutSource(); vw.tab("run");
  };
  if (jobs.some((j) => j.status === "running")) { if (!simPoll) simPoll = setInterval(refreshJobs, 2000); }
  else if (simPoll) { clearInterval(simPoll); simPoll = null; loadSources(); }
}
$("#simgen").onclick = async () => {
  const cfg = { lidar: {}, robot: {}, odom: {}, seed: $("#simseed").value, laps: $("#simlaps").value };
  for (const i of document.querySelectorAll("#tab-sim input[data-sec]")) cfg[i.dataset.sec][i.dataset.k] = i.value === "" ? null : Number(i.value);
  try {
    const r = await vw.api("/api/sim/generate", { env: $("#simenv").value, name: $("#simname").value || $("#simenv").value, config: cfg });
    $("#simgenmsg").textContent = `generating ${r.name}…`;
    refreshJobs();
  } catch (e) { err(e); }
};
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

// ---- GPU: offline jobs on finished runs -----------------------------------------------------------------------------
let GPU = null, gpuPoll = null;
async function loadGpu() {
  try { GPU = await vw.api("/api/gpu/info"); } catch (e) { GPU = { available: false, why: e.message, options: {} }; }
  $("#gpuopts").innerHTML = Object.entries(GPU.options || {}).map(([k, o]) =>
    `<tr title="${o.help}"><td>${k.replace(/_/g, " ")}</td><td><input data-k="${k}" type="number" step="any" min="${o.min}" max="${o.max}" value="${o.default}" style="width: 80px"></td></tr>`).join("");
  $("#gpustart").disabled = !GPU.available;
  $("#gpumsg").textContent = GPU.available ? "" : "unavailable: " + (GPU.why || "");
  fillGpuRuns();
  refreshGpuJobs();
}
function fillGpuRuns() {
  const sel = $("#gpurun"), cur = sel.value || (S && S.run);
  const ok = runs.filter((r) => r.status !== "running" && r.framework !== "cartographer");
  sel.innerHTML = ok.map((r) => `<option value="${r.id}">${r.id}</option>`).join("");
  if (cur && ok.some((r) => r.id === cur)) sel.value = cur;
}
const pct = (j) => j.status === "running" ? `${j.stage} ${Math.round(100 * (j.progress || 0))}%` : j.status;
async function refreshGpuJobs() {
  let jobs = [];
  try { jobs = await vw.api("/api/gpu/jobs"); } catch { /* none */ }
  gpuJobsCache = jobs;
  if (S && S.gpu) renderGpuReport();
  const shown = S && S.gpu_job;
  $("#gpujobs tbody").innerHTML = jobs.length ? jobs.map((j) => {
    const r = j.result || {};
    const err = r.ate_before_cm != null ? `${fmt(r.ate_before_cm, 1)} → <b>${fmt(r.ate_after_cm, 1)}</b> cm` : "no ground truth";
    const loops = j.result ? `${r.accepted}/${r.pairs} loops` : "";
    const opts = j.options && j.options.odom_dist ? " · odom distance" : "";
    return `<tr class="${shown === j.id ? "sel" : ""}"><td style="white-space: normal">
      <div style="word-break: break-all">${j.run}</div>
      <div class="vw-hint">${j.id}${opts} · <b>${pct(j)}</b></div>
      ${j.error ? `<div class="vw-hint" style="color:#dc2626">${j.error}</div>` : ""}
      ${j.result ? `<div>${err} · ${loops} · ${fmt(r.t_gpu_search_s, 0)} s GPU</div>` : ""}
      ${j.status === "done" ? `<div class="vw-row"><button class="vw-btn small" data-show="${j.run}|${j.id}" title="${j.compare ? "maps and trajectories before and after, in the 3D view" : "the refined trajectory (an older job: no maps)"}">${j.compare ? "Compare" : "Show"}</button>
        <a class="vw-btn small ghost" href="/api/gpu/download?run=${encodeURIComponent(j.run)}&job=${encodeURIComponent(j.id)}" download>TUM</a></div>` : ""}</td></tr>`;
  }).join("") : `<tr><td class="vw-hint">no jobs yet</td></tr>`;
  for (const b of $("#gpujobs").querySelectorAll("button[data-show]")) {
    b.onclick = () => {
      const [run, job] = b.dataset.show.split("|");
      vw.api("/api/gpu/show", { run, job, on: true }).then((r) => { if (S) S.gpu = r.gpu; refreshGpuJobs(); }, err);
    };
  }
  renderGpuCompare();
  if (jobs.some((j) => j.status === "running")) { if (!gpuPoll) gpuPoll = setInterval(refreshGpuJobs, 1500); }
  else if (gpuPoll) { clearInterval(gpuPoll); gpuPoll = null; }
}
$("#gpustart").onclick = async () => {
  const b = { run: $("#gpurun").value, odom_dist: $("#gpuodom").checked };
  for (const i of $("#gpuopts").querySelectorAll("input[data-k]")) b[i.dataset.k] = Number(i.value);
  try { await vw.api("/api/gpu/start", b); $("#gpumsg").textContent = "started"; refreshGpuJobs(); } catch (e) { err(e); }
};
const LAYERS = { map_in: ["#3b82f6", "map before"], map_out: ["#ea580c", "map after"], traj_in: ["#2563eb", "trajectory before"],
  traj_out: ["#ea580c", "trajectory after"], gt: ["#86efac", "ground truth (aligned, wide band)"], loops: ["#9333ea", "accepted loops"] };
let gpuJobsCache = [];
function renderGpuCompare() {
  const g = S && S.gpu, card = $("#gpucmp");
  card.style.display = g ? "" : "none";
  if (!g) { renderGpuReport(); return; }
  $("#gpushown").textContent = g.job;
  renderGpuReport();
  $("#gpulayers").innerHTML = Object.entries(LAYERS).filter(([k]) => g.have[k]).map(([k, [c, label]]) =>
    `<label class="vw-switch" style="display: block"><input type="checkbox" data-layer="${k}" ${g.layers[k] ? "checked" : ""}>
     <span style="display: inline-block; width: 18px; height: 4px; background: ${c}; vertical-align: middle; margin-right: 6px"></span>${label}
     ${g.points[k] ? `<span class="vw-hint">${g.points[k].toLocaleString()} pts</span>` : ""}</label>`).join("");
  for (const i of $("#gpulayers").querySelectorAll("input[data-layer]")) {
    i.onchange = () => gpuLayers({ [i.dataset.layer]: i.checked });
  }
  $("#gpurun_vis").checked = !g.hide_run;
  const run = (S && S.run) || "", j = gpuJobs().find((x) => x.id === g.job);
  const r = (j && j.result) || {};
  $("#gpucmpstats").innerHTML = j && j.result ? `
    <tr><td>error vs ground truth</td><td>${r.ate_before_cm != null ? `${fmt(r.ate_before_cm, 2)} → <b>${fmt(r.ate_after_cm, 2)}</b> cm` : "no ground truth"}</td></tr>
    <tr><td>loops accepted</td><td>${r.accepted} of ${r.pairs} pairs${r.accepted_loops_wrong_gt_20cm != null ? ` (${r.accepted_loops_wrong_gt_20cm} off > 20 cm)` : ""}</td></tr>
    <tr><td>keyframes</td><td>${r.keyframes}</td></tr>
    <tr><td>time</td><td>maps ${fmt(r.t_maps_s, 0)} s · GPU ${fmt(r.t_gpu_search_s, 0)} s · graph ${fmt(r.t_graph_s, 1)} s</td></tr>` : "";
}
function gpuJobs() { return gpuJobsCache; }

// ---- ground-truth error report of the compared job ----------------------------------------------------------------
let repKey = "";
async function renderGpuReport() {
  const g = S && S.gpu, card = $("#gpurep");
  const j = g && gpuJobs().find((x) => x.id === g.job);
  if (!g || !j || !j.report) { card.style.display = "none"; repKey = ""; return; }
  const key = j.run + "|" + j.id;
  if (key === repKey) return;
  repKey = key;
  let r;
  try { r = await vw.api(`/api/gpu/report?run=${encodeURIComponent(j.run)}&job=${encodeURIComponent(j.id)}`); }
  catch { card.style.display = "none"; return; }
  card.style.display = "";
  $("#gpurepjob").textContent = `${r.before.path_m} m · ${r.before.poses.toLocaleString()} poses`;
  const B = r.before, A = r.after;
  const row = (label, b, a, unit, k = 2, better = "lower") => {
    if (b == null || a == null) return "";
    const d = a - b, rel = Math.abs(b) > 1e-9 ? d / Math.abs(b) : 0;
    const good = better === "lower" ? d < 0 : better === "one" ? Math.abs(a - 1) < Math.abs(b - 1) : d > 0;
    const same = Math.abs(rel) < 0.02;
    const mark = same ? `<span class="vw-hint">≈</span>` :
      `<span style="color: ${good ? "#15803d" : "#b91c1c"}">${good ? "▼" : "▲"} ${Math.abs(100 * rel).toFixed(0)}%</span>`;
    return `<tr><td>${label}</td><td style="text-align: right">${Number(b).toFixed(k)}</td>
      <td style="text-align: right"><b>${Number(a).toFixed(k)}</b></td><td style="text-align: right">${mark}</td><td class="vw-hint">${unit}</td></tr>`;
  };
  const rp = (x, f) => (x ? x[f] : null);
  $("#gpureptab").innerHTML = `<tr><th></th><th style="text-align: right">before</th><th style="text-align: right">after</th><th></th><th></th></tr>` +
    row("absolute RMSE", B.ate_rmse_cm, A.ate_rmse_cm, "cm") + row("absolute median", B.ate_median_cm, A.ate_median_cm, "cm") +
    row("absolute p95", B.ate_p95_cm, A.ate_p95_cm, "cm") + row("absolute max", B.ate_max_cm, A.ate_max_cm, "cm") +
    row("heading RMSE", B.heading_rmse_deg, A.heading_rmse_deg, "°", 3) +
    row("relative 1 m", rp(B.rpe_1m, "t_mean_cm"), rp(A.rpe_1m, "t_mean_cm"), "cm") +
    row("relative 10 m", rp(B.rpe_10m, "t_mean_cm"), rp(A.rpe_10m, "t_mean_cm"), "cm") +
    row("rotation / 10 m", rp(B.rpe_10m, "r_mean_deg"), rp(A.rpe_10m, "r_mean_deg"), "°", 3) +
    row("path length / true", B.length_ratio, A.length_ratio, "", 4, "one");
  drawErrChart(B.series, A.series);
}
function drawErrChart(b, a) {
  const box = $("#gpuchart"), W = Math.max(260, box.clientWidth || 320), H = 150, m = { l: 40, r: 10, t: 22, b: 26 };
  const xs = b.dist_m, xmax = xs[xs.length - 1] || 1, ymax = Math.max(...b.err_cm, ...a.err_cm, 1e-6);
  const nice = (v) => { const p = Math.pow(10, Math.floor(Math.log10(v))); for (const f of [1, 2, 5, 10]) if (f * p >= v) return f * p; return 10 * p; };
  const yt = nice(ymax / 3), ytop = Math.ceil(ymax / yt) * yt;
  const X = (v) => m.l + (W - m.l - m.r) * v / xmax, Y = (v) => H - m.b - (H - m.t - m.b) * v / ytop;
  const path = (d) => d.map((v, i) => `${i ? "L" : "M"}${X(xs[i]).toFixed(1)},${Y(v).toFixed(1)}`).join("");
  let grid = "";
  for (let v = 0; v <= ytop + 1e-9; v += yt)
    grid += `<line x1="${m.l}" x2="${W - m.r}" y1="${Y(v)}" y2="${Y(v)}" stroke="#e5e7eb"/><text x="${m.l - 4}" y="${Y(v) + 3}" text-anchor="end" font-size="10" fill="#6b7280">${+v.toFixed(2)}</text>`;
  const xt = nice(xmax / 4);
  for (let v = 0; v <= xmax + 1e-9; v += xt) grid += `<text x="${X(v)}" y="${H - m.b + 13}" text-anchor="middle" font-size="10" fill="#6b7280">${+v.toFixed(0)}</text>`;
  box.innerHTML = `<svg width="${W}" height="${H}" style="display: block">${grid}
    <text x="${m.l}" y="12" font-size="10" fill="#6b7280">error (cm) along the path (m)</text>
    <g font-size="10" fill="#374151"><rect x="${W - 150}" y="5" width="12" height="3" fill="#2563eb"/><text x="${W - 134}" y="10">before</text>
      <rect x="${W - 90}" y="5" width="12" height="3" fill="#ea580c"/><text x="${W - 74}" y="10">after</text></g>
    <path d="${path(b.err_cm)}" fill="none" stroke="#2563eb" stroke-width="2"/>
    <path d="${path(a.err_cm)}" fill="none" stroke="#ea580c" stroke-width="2"/>
    <line id="gpuxh" y1="${m.t}" y2="${H - m.b}" stroke="#9ca3af" stroke-dasharray="3 3" visibility="hidden"/>
    <rect x="${m.l}" y="${m.t}" width="${W - m.l - m.r}" height="${H - m.t - m.b}" fill="transparent" id="gpuhit"/></svg>
    <div id="gputip" class="vw-hint" style="position: absolute; display: none; background: #fff; border: 1px solid #e5e7eb; border-radius: 4px; padding: 3px 6px; pointer-events: none; white-space: nowrap"></div>`;
  const hit = $("#gpuhit"), xh = $("#gpuxh"), tip = $("#gputip");
  hit.onmousemove = (ev) => {
    const r = hit.getBoundingClientRect(), d = (ev.clientX - r.left) / r.width * xmax;
    let i = 0; while (i < xs.length - 1 && xs[i + 1] < d) i++;
    xh.setAttribute("x1", X(xs[i])); xh.setAttribute("x2", X(xs[i])); xh.setAttribute("visibility", "visible");
    tip.style.display = "block"; tip.innerHTML = `${xs[i].toFixed(1)} m · t ${b.t_s[i].toFixed(0)} s<br>
      <span style="color:#2563eb">■</span> before ${b.err_cm[i].toFixed(1)} cm · <span style="color:#ea580c">■</span> after ${a.err_cm[i].toFixed(1)} cm`;
    const x = X(xs[i]); tip.style.left = `${Math.min(x + 8, W - 170)}px`; tip.style.top = `${m.t}px`;
  };
  hit.onmouseleave = () => { xh.setAttribute("visibility", "hidden"); tip.style.display = "none"; };
}
function gpuLayers(layers, extra = {}) {
  const g = S && S.gpu;
  if (!g) return;
  vw.api("/api/gpu/show", { run: S.run, job: g.job, layers, ...extra }).then((r) => { if (r.gpu) { S.gpu = r.gpu; renderGpuCompare(); } }, err);
}
$("#gpurun_vis").onchange = (e) => gpuLayers({}, { hide_run: !e.target.checked });
for (const b of document.querySelectorAll("#gpucmp button[data-preset]")) {
  b.onclick = () => {
    const p = b.dataset.preset, before = p !== "after", after = p !== "before";
    gpuLayers({ map_in: before, traj_in: before, map_out: after, traj_out: after }, { hide_run: true });
  };
}
$("#gpuhide").onclick = () => vw.api("/api/gpu/show", { on: false }).then(() => { if (S) S.gpu = null; renderGpuCompare(); refreshGpuJobs(); }, err);

// ---- CAD: the run's CAD map (cad_cv) --------------------------------------------------------------------------------
const CADL = { walls: ["#7c3aed", "walls"], arcs: ["#16a34a", "arcs"], doors: ["#16a34a", "doors"], openings: ["#86efac", "openings"],
  occludeds: ["#9ca3af", "occluded gaps"], blockeds: ["#f59e0b", "blocked gaps"], pts_structure: ["#9ca3af", "points: structure"],
  pts_clutter: ["#f59e0b", "points: clutter"], pts_transient: ["#ef4444", "points: transient"], pts_other: ["#93c5fd", "points: other"] };
let lastCadKey = "";
function renderCad() {
  const c = S && S.cad;
  $("#cadlayerscard").style.display = c ? "" : "none";
  $("#cadstatscard").style.display = c ? "" : "none";
  if (!c) return;
  const st = c.stats, g = st.gaps || {};
  $("#cadlayers").innerHTML = Object.entries(CADL).map(([k, [col, label]]) => {
    const n = k.startsWith("pts_") ? ` <span class="vw-hint">${fmt(st.labels_pct[k.slice(4)], 1)} %</span>` : "";
    return `<label class="vw-switch" style="display: block"><input type="checkbox" data-cadlayer="${k}" ${c.layers[k] ? "checked" : ""}>
      <span style="display: inline-block; width: 18px; height: 4px; background: ${col}; vertical-align: middle; margin-right: 6px"></span>${label}${n}</label>`;
  }).join("");
  for (const i of $("#cadlayers").querySelectorAll("input[data-cadlayer]")) i.onchange = () => cadShow({ layers: { [i.dataset.cadlayer]: i.checked } });
  $("#cadrunvis").checked = !c.hide_run;
  $("#cadstats").innerHTML = `
    <tr><td>point map</td><td>${st.points.toLocaleString()} points · ${st.points_MB} MB</td></tr>
    <tr><td>CAD map</td><td><b>${st.walls} walls</b>, ${fmt(st.length_m, 0)} m${st.arcs ? `, ${st.arcs} arcs` : ""} · ${st.cad_kB} kB</td></tr>
    <tr><td>smaller by</td><td><b>${Math.round(st.points_MB * 1000 / Math.max(st.cad_kB, 1e-6)).toLocaleString()}×</b></td></tr>
    <tr><td>points on a wall</td><td>${fmt(st.labels_pct.structure, 1)} % (clutter ${fmt(st.labels_pct.clutter, 1)} %, transient ${fmt(st.labels_pct.transient, 1)} %)</td></tr>
    <tr><td>directions</td><td>${st.directions} (${st.perpendicular_pairs} perpendicular pairs)</td></tr>
    <tr><td>virtual lines</td><td>${st.virtual_lines}</td></tr>
    <tr><td>gaps</td><td>doors ${g.door ?? 0} · openings ${g.opening ?? 0} · occluded ${g.occluded ?? 0} · blocked ${g.blocked ?? 0}</td></tr>
    <tr><td>corners snapped</td><td>${st.snapped_ends ?? "–"}</td></tr>
    <tr><td>time</td><td>${st.elapsed_s} s${st.chunks ? ` · ${st.chunks} stretches` : ""}</td></tr>`;
}
function cadShow(extra) { vw.api("/api/cad/show", extra).then((r) => { if (S) S.cad = r.cad; renderCad(); }, err); }
$("#cadbuild").onclick = async () => {
  $("#cadmsg").textContent = "building…"; $("#cadbuild").disabled = true;
  try {
    const r = await vw.api("/api/cad/build", cadOpts());
    if (S) S.cad = r.cad; renderCad(); $("#cadmsg").textContent = "";
  } catch (e) { $("#cadmsg").textContent = ""; err(e); }
  $("#cadbuild").disabled = false;
};
function cadOpts() {
  return { chunk: $("#cadchunk").checked, chunk_m: Number($("#cadchunkm").value), constraints: $("#cadcons").checked,
           corner: $("#cadcorner").checked, arcs: $("#cadarcs").checked };
}
$("#cadrunvis").onchange = (e) => cadShow({ hide_run: !e.target.checked });
for (const b of document.querySelectorAll("button[data-cadpreset]")) {
  b.onclick = () => {
    const p = b.dataset.cadpreset, L = {};
    for (const k of Object.keys(CADL)) L[k] = p === "all" ? true : p === "plan" ? !k.startsWith("pts_") && k !== "occludeds" && k !== "blockeds" : k.startsWith("pts_") || k === "walls";
    cadShow({ layers: L, hide_run: p !== "all" });
  };
}
$("#cadhide").onclick = () => cadShow({ on: false });
(async () => { try { const i = await vw.api("/api/cad/info"); if (!i.available) { $("#cadbuild").disabled = true; $("#cadmsg").textContent = i.why; } } catch { /* */ } })();

(async function init() {
  S = await vw.api("/api/state");
  await refreshRuns();
  await loadSources().catch(err);
  loadSim().catch(err);
  refreshJobs().catch(() => {});
  setInterval(refreshRuns, 5000);
  loadGpu();
  setInterval(() => { fillGpuRuns(); }, 5000);
  try { renderEditor(await vw.api("/api/edit/status")); } catch { /* none */ }
  loadEvents();
})();

// ---- map export (Map tab): a point cloud and / or an occupancy grid of the shown run, for localisation ---------------
function mxOpts() {
  return { type: vw.seg($("#mxtype")), voxel: Number($("#mxvoxel").value), voxel_min: Number($("#mxvmin").value),
           grid_res: Number($("#mxres").value), origin: mxOrigin(), name: $("#mxname").value.trim() };
}
const kb = (n) => (n > 1e6 ? (n / 1e6).toFixed(1) + " MB" : (n / 1e3).toFixed(0) + " kB");
function renderMx(r) {
  const box = $("#mxresult");
  if (!r) { box.style.display = "none"; return; }
  box.style.display = "";
  const url = (name) => `/api/mapexport/download?id=${encodeURIComponent(r.id)}&name=${name}`;
  $("#mxpreview").src = url("preview.png") + "&t=" + r.id;
  const J = r.export, F = J.frame, rows = [[r.library ? "map (library)" : "export (run folder)", r.id], ["saved in", `<span style="word-break: break-all">${r.dir}</span>`], ["frame origin (in SLAM)", `${F.origin_in_slam.x.toFixed(2)}, ${F.origin_in_slam.y.toFixed(2)} m, ${F.origin_in_slam.yaw_deg.toFixed(1)}°`]];
  if (J.points) rows.push(["point cloud", `${J.points.points.toLocaleString()} points (${J.points.voxel_m} m voxels with ≥ ${J.points.voxel_min ?? 1} hits, from ${J.points.raw_hits.toLocaleString()} hits)`]);
  if (J.grid) rows.push(["grid", `${J.grid.width} × ${J.grid.height} cells at ${J.grid.resolution_m} m; origin ${J.grid.origin[0].toFixed(2)}, ${J.grid.origin[1].toFixed(2)}`]);
  rows.push(["time", `${J.elapsed_s} s`]);
  $("#mxstats").innerHTML = rows.map(([k, v]) => `<tr><td>${k}</td><td>${v}</td></tr>`).join("");
  $("#mxfiles").innerHTML = r.files.filter((f) => f !== "preview.png")
    .map((f) => `<a class="vw-btn small${f === "map_export.zip" ? " primary" : ""}" href="${url(f)}" download title="${kb(r.sizes[f])}">${f === "map_export.zip" ? "all (zip)" : f}</a>`).join("");
}
$("#mxrun").onclick = async () => {
  $("#mxmsg").textContent = "exporting… (large maps take a few minutes)"; $("#mxrun").disabled = true;
  try { const r = await vw.api("/api/mapexport/run", mxOpts()); renderMx(r.result); $("#mxmsg").textContent = `saved as ${r.result.id}: the Loc tab lists it`; loadLoc(); }
  catch (e) { $("#mxmsg").textContent = e.message || e; }
  $("#mxrun").disabled = false;
};
let mxRun = null;
vw.on("state", (s) => {  // the shown run's latest export, when the run changes
  if (s.run === mxRun) return;
  mxRun = s.run;
  vw.api("/api/mapexport/last").then((r) => { renderMx(r.result); setOriginFields(r.origin); }, () => renderMx(null));
});
(async () => { try { const i = await vw.api("/api/mapexport/info"); if (!i.available) { $("#mxrun").disabled = true; $("#mxmsg").textContent = i.why; } } catch { /* */ } })();

// the origin: the fields, the 3D handle (dragging it publishes "mx-origin"), the align / corner suggestions
const mxOrigin = () => [Number($("#mxox").value), Number($("#mxoy").value), Number($("#mxoyaw").value)];
function setOriginFields(o) {
  if (!o) return;
  $("#mxox").value = o.x.toFixed(3); $("#mxoy").value = o.y.toFixed(3); $("#mxoyaw").value = o.yaw_deg.toFixed(2);
  if ("edit" in o) $("#mxedit").checked = $("#showorigin").checked = o.edit;
  drawPreview();
}
vw.on("mx-origin", setOriginFields);
const pushOrigin = () => { const [x, y, yaw_deg] = mxOrigin(); vw.api("/api/mapexport/origin", { x, y, yaw_deg }).catch(err); };
for (const id of ["#mxox", "#mxoy", "#mxoyaw"]) $(id).onchange = pushOrigin;
function showOriginHandle(on) {  // the two switches (Export map, Display) show / hide the one handle
  $("#mxedit").checked = $("#showorigin").checked = on;
  const [x, y, yaw_deg] = mxOrigin();
  vw.api("/api/mapexport/origin", { edit: on, x, y, yaw_deg }).catch(err);
}
$("#mxedit").onchange = (e) => showOriginHandle(e.target.checked);
$("#showorigin").onchange = (e) => showOriginHandle(e.target.checked);
async function suggest(what) {
  $("#mxmsg").textContent = what === "align" ? "finding the walls' direction…" : "finding the corner…";
  try { const r = await vw.api("/api/mapexport/suggest", { what, origin: mxOrigin() }); setOriginFields(r.origin); $("#mxmsg").textContent = ""; }
  catch (e) { $("#mxmsg").textContent = e.message || e; }
}
$("#mxalign").onclick = () => suggest("align");
$("#mxcorner").onclick = () => suggest("corner");
$("#mxreset").onclick = () => { setOriginFields({ x: 0, y: 0, yaw_deg: 0 }); pushOrigin(); };

// ---- the live preview: the run's wall points transformed into the origin's frame and voxel-filtered in the browser,
// redrawn as the origin, the voxel, the minimum hits or the type change (the full export is not needed to see them)
let PV = null, pvRun = null, pvQueued = false;
const b64 = (s, T) => { const b = Uint8Array.from(atob(s), (c) => c.charCodeAt(0)); return new T(b.buffer); };
async function loadPreview() {
  if (!S || !S.run || S.run === pvRun) return;
  pvRun = S.run; PV = null; $("#mxpvinfo").textContent = "loading…"; drawPreview();
  try {
    const r = await vw.api("/api/mapexport/preview");
    const p = b64(r.pts, Int32Array), t = b64(r.traj, Int32Array);
    PV = { res: r.res, n: r.n, x: new Float32Array(r.n), y: new Float32Array(r.n), c: b64(r.cnt, Uint16Array),
           seen: r.seen ? b64(r.seen, Uint8Array) : new Uint8Array(r.n),
           tx: new Float32Array(t.length / 2), ty: new Float32Array(t.length / 2) };
    for (let i = 0; i < r.n; i++) { PV.x[i] = p[2 * i] / 100; PV.y[i] = p[2 * i + 1] / 100; }
    for (let i = 0; i < t.length / 2; i++) { PV.tx[i] = t[2 * i] / 100; PV.ty[i] = t[2 * i + 1] / 100; }
    $("#mxpvinfo").textContent = "";
  } catch (e) { $("#mxpvinfo").textContent = e.message || e; }
  drawPreview();
}
function drawPreview() {
  if (pvQueued) return;
  pvQueued = true;
  requestAnimationFrame(() => { pvQueued = false; renderPreview(); });
}
function renderPreview() {
  const cv = $("#mxcanvas"), d = devicePixelRatio || 1, W = cv.clientWidth, H = cv.clientHeight;
  if (!W || !H) return;
  if (cv.width !== W * d || cv.height !== H * d) { cv.width = W * d; cv.height = H * d; }
  const g = cv.getContext("2d"); g.setTransform(d, 0, 0, d, 0, 0); g.clearRect(0, 0, W, H);
  if (!PV) { g.fillStyle = "#888"; g.font = "12px system-ui"; g.fillText(S && S.run ? "loading the map…" : "show a finished run", 10, 20); return; }
  const [ox, oy, oyaw] = mxOrigin(), c = Math.cos(oyaw * Math.PI / 180), sn = Math.sin(oyaw * Math.PI / 180);
  const type = vw.seg($("#mxtype")), grid = type === "grid";
  const cell = Math.max(PV.res, grid ? Number($("#mxres").value) || 0.05 : Number($("#mxvoxel").value) || 0.05);
  const vmin = Math.max(1, Number($("#mxvmin").value) || 1);
  // origin transform, then the voxel filter (sum of hits per cell, centroid)
  const bins = new Map();
  for (let i = 0; i < PV.n; i++) {
    if (PV.seen[i]) continue;  // seen through by later beams (people, ghosts): the export drops it too
    const dx = PV.x[i] - ox, dy = PV.y[i] - oy, xe = c * dx + sn * dy, ye = -sn * dx + c * dy;
    const k = Math.floor(xe / cell) * 1048576 + Math.floor(ye / cell), w = PV.c[i];
    const b = bins.get(k);
    if (b) { b[0] += xe * w; b[1] += ye * w; b[2] += w; } else bins.set(k, [xe * w, ye * w, w]);
  }
  const X = [], Y = [];
  for (const b of bins.values()) if (b[2] >= vmin) { X.push(b[0] / b[2]); Y.push(b[1] / b[2]); }
  if (!X.length) return;
  // the view: the kept points' extent (robust), the origin always inside
  const q = (A, f) => { const s = Float32Array.from(A).sort(); return s[Math.floor(f * (s.length - 1))]; };
  let x0 = Math.min(q(X, 0.002), 0), x1 = Math.max(q(X, 0.998), 0), y0 = Math.min(q(Y, 0.002), 0), y1 = Math.max(q(Y, 0.998), 0);
  const pad = 0.04 * Math.max(x1 - x0, y1 - y0, 1); x0 -= pad; x1 += pad; y0 -= pad; y1 += pad;
  const sc = Math.min(W / (x1 - x0), H / (y1 - y0)), mx = (W - (x1 - x0) * sc) / 2, my = (H - (y1 - y0) * sc) / 2;
  const U = (x) => mx + (x - x0) * sc, V = (y) => H - my - (y - y0) * sc;
  // the exported frame's grid lines (every 1, 5, 10 ... m)
  const step = [1, 2, 5, 10, 20, 50, 100].find((s) => s * sc > 40) || 100;
  g.strokeStyle = "#f0f0f2"; g.lineWidth = 1;
  for (let x = Math.ceil(x0 / step) * step; x <= x1; x += step) { g.beginPath(); g.moveTo(U(x), 0); g.lineTo(U(x), H); g.stroke(); }
  for (let y = Math.ceil(y0 / step) * step; y <= y1; y += step) { g.beginPath(); g.moveTo(0, V(y)); g.lineTo(W, V(y)); g.stroke(); }
  // the walls: points or grid cells
  g.fillStyle = "#28282e";
  const px = Math.max(1, grid ? cell * sc : 1.4);
  for (let i = 0; i < X.length; i++) {
    if (grid) g.fillRect(U(Math.floor(X[i] / cell) * cell), V(Math.floor(Y[i] / cell) * cell + cell), px, px);
    else g.fillRect(U(X[i]) - px / 2, V(Y[i]) - px / 2, px, px);
  }
  // the trajectory in the exported frame
  g.strokeStyle = "#f47230"; g.lineWidth = 1.5; g.beginPath();
  for (let i = 0; i < PV.tx.length; i++) {
    const dx = PV.tx[i] - ox, dy = PV.ty[i] - oy, u = U(c * dx + sn * dy), v = V(-sn * dx + c * dy);
    if (i) g.lineTo(u, v); else g.moveTo(u, v);
  }
  g.stroke();
  // the origin: x (red), y (green)
  const ou = U(0), ov = V(0), L = 26;
  g.lineWidth = 3;
  g.strokeStyle = "#dc2626"; g.beginPath(); g.moveTo(ou, ov); g.lineTo(ou + L, ov); g.stroke();
  g.strokeStyle = "#16a34a"; g.beginPath(); g.moveTo(ou, ov); g.lineTo(ou, ov - L); g.stroke();
  g.fillStyle = "#555"; g.font = "11px system-ui";
  g.fillText(`${X.length.toLocaleString()} ${grid ? "cells" : "points"} · ${cell.toFixed(2)} m · ≥ ${vmin} hits · grid ${step} m`, 6, H - 6);
  g.fillText(`x ${x0.toFixed(1)} … ${x1.toFixed(1)} m, y ${y0.toFixed(1)} … ${y1.toFixed(1)} m`, 6, 14);
}
vw.on("mx-origin", drawPreview);
for (const id of ["#mxox", "#mxoy", "#mxoyaw", "#mxvoxel", "#mxvmin", "#mxres"]) $(id).addEventListener("input", drawPreview);
$("#mxtype").addEventListener("change", drawPreview);
$("#mxfocus").onclick = () => { pushOrigin(); vw.api("/api/mapexport/focus", { span: 25 }).catch(err); };
vw.on("state", () => loadPreview());
vw.onTab(() => requestAnimationFrame(drawPreview));
addEventListener("resize", drawPreview);

// ---- Loc tab: a log localized against an exported map -------------------------------------------------------------
let LOC = null, locJobs = { jobs: [], shown: null, layers: {}, hide_run: true }, locPoll = null;
const LOC_LAYERS = { map: ["#3c3c3c", "map (points or grid)"], traj: ["#2563eb", "localized trajectory"], slam: ["#fbaa78", "SLAM trajectory (the map's, wide band)"], gt: ["#15803d", "ground truth (map frame)"],
  scan: ["#dc2626", "current scan"], parts: ["#ea580c", "AMCL particles"], robot: ["#6b7280", "robot"],
  links: ["#be185d", "error links (pose → reference, > 10 cm)"], flags: ["#7c3aed", "lost ◆ red / rescued ● violet scans (GICP, ICP)"] };
async function loadLoc() {
  try { LOC = await vw.api("/api/loc/info"); }
  catch (e) {  // a 404: the page is newer than the running server (static files are re-read, Python is not)
    const old = /not found/i.test(e.message || "");
    LOC = { available: false, why: old ? "the viewer server is older than this page: restart the viewer (app.py)" : e.message, maps: [], logs: [] };
  }
  const ms = $("#locmap"), cur = ms.value;
  const opt = (m) => `<option value="${m.id}" title="${m.dir}">${m.library ? m.name : `${m.dataset || "?"} · ${m.name}`}${m.library && m.dataset ? ` · ${m.dataset}` : ""} · ${m.type || [m.has_points && "points", m.has_grid && "grid"].filter(Boolean).join(" + ")}</option>`;
  const lib = LOC.maps.filter((m) => m.library), old = LOC.maps.filter((m) => !m.library);
  ms.innerHTML = LOC.maps.length ? (lib.length ? `<optgroup label="map library">${lib.map(opt).join("")}</optgroup>` : "") +
      (old.length ? `<optgroup label="older exports (run folders)">${old.map(opt).join("")}</optgroup>` : "")
    : `<option value="">no maps: Map tab, Export map</option>`;
  if (cur && LOC.maps.some((m) => m.id === cur)) ms.value = cur;
  const ls = $("#loclog"), lcur = ls.value;
  ls.innerHTML = LOC.logs.map((l) => `<option value="${l.name}">${l.name}${l.gt ? " (ground truth)" : ""}</option>`).join("");
  if (lcur && LOC.logs.some((l) => l.name === lcur)) ls.value = lcur; else locDefaultLog();
  $("#locstart").disabled = !LOC.available;
  $("#locmsg").textContent = LOC.available ? "" : "unavailable: " + (LOC.why || "");
  locAbout();
  refreshLocJobs();
  if (LOC.available && curTab() === "loc") locPreview();  // the Loc tab: its map and start pose in the 3D view
}
// the start pose: the chosen map and the log's first scan in the 3D view; the handle and the fields follow the mode
let locPvT = null;
const locFields = () => [Number($("#locx").value), Number($("#locy").value), Number($("#locyaw").value)];
function locPreview(extra = {}) {
  clearTimeout(locPvT);
  locPvT = setTimeout(async () => {
    if (!$("#locmap").value) return;
    const mode = vw.seg($("#locinit"));
    try {
      const r = await vw.api("/api/loc/preview", { map: $("#locmap").value, log: $("#loclog").value, method: vw.seg($("#locmethod")),
        init_mode: mode, init: locFields(), ...extra });
      if (r.pose && mode !== "manual") { $("#locx").value = r.pose[0].toFixed(2); $("#locy").value = r.pose[1].toFixed(2); $("#locyaw").value = r.pose[2].toFixed(1); }
      $("#locpvnote").innerHTML = (r.note ? `<span style="color:#dc2626">${r.note}</span> · ` : "") +
        `the ${r.kind === "grid" ? "grid" : "point map"} and the log's first scan (red, at the start pose) are in the 3D view`;
    } catch (e) { $("#locpvnote").textContent = e.message || e; }
  }, 150);
}
$("#locinit").addEventListener("change", () => locPreview({ move_handle: true }));
$("#locpvframe").onclick = () => vw.api("/api/loc/frame", {}).catch(err);
$("#locpvclear").onclick = () => { $("#locedit").checked = false; vw.api("/api/loc/pose", { edit: false }).catch(() => {}); vw.api("/api/loc/preview", {}).catch(err); };
function locMap() { return LOC && LOC.maps.find((m) => m.id === $("#locmap").value); }
function locDefaultLog() {  // the log the map was built from
  const m = locMap();
  if (m && LOC.logs.some((l) => l.name === m.dataset)) $("#loclog").value = m.dataset;
}
function locAbout() {
  const m = locMap(), meth = vw.seg($("#locmethod")), log = $("#loclog").value;
  const amcl = meth === "amcl";
  $("#locpreset").style.display = $("#locpresetl").style.display = amcl ? "" : "none";
  $("#locevery").disabled = meth === "ours";
  if (!m) { $("#locabout").textContent = ""; return; }
  const need = amcl ? m.has_grid : m.has_points;
  const o = m.origin;
  $("#locabout").innerHTML = [
    `map: ${m.has_points ? `${(m.points || 0).toLocaleString()} points at ${m.voxel} m` : "no point cloud"} · ${m.has_grid ? `grid ${m.grid[0]}×${m.grid[1]} at ${m.grid_res} m` : "no grid"}`,
    `frame: origin (${o.x.toFixed(2)}, ${o.y.toFixed(2)}, ${o.yaw_deg.toFixed(1)}°) of the SLAM frame`,
    `<span style="word-break: break-all">${m.dir}</span>`,
    need ? "" : `<span style="color:#dc2626">${meth} needs a ${amcl ? "grid" : "point cloud"}: export with type both</span>`,
    log === m.dataset ? "the log the map was built from: the map's start is its start pose" : "another log: choose its start pose (ground truth, or set it)",
  ].filter(Boolean).join("<br>");
}
$("#locmap").onchange = () => { locDefaultLog(); locAbout(); locPreview(); };
$("#locreload").onclick = () => loadLoc();
$("#loclog").onchange = () => { locAbout(); locPreview(); };
$("#locmethod").addEventListener("change", () => { locAbout(); locPreview(); });
for (const id of ["#locx", "#locy", "#locyaw"]) $(id).addEventListener("change", () => { vw.seg($("#locinit"), "manual"); locPreview({ move_handle: true }); });
$("#locedit").onchange = (e) => { if (e.target.checked) locPreview({ edit: true, move_handle: true }); else vw.api("/api/loc/pose", { edit: false }).catch(err); };
vw.on("loc-pose", (p) => {
  $("#locx").value = p.x.toFixed(2); $("#locy").value = p.y.toFixed(2); $("#locyaw").value = p.yaw_deg.toFixed(1);
  vw.seg($("#locinit"), "manual");
});
$("#locstart").onclick = async () => {
  const b = { map: $("#locmap").value, log: $("#loclog").value, method: vw.seg($("#locmethod")), preset: vw.seg($("#locpreset")),
    init_mode: vw.seg($("#locinit")), init: [Number($("#locx").value), Number($("#locy").value), Number($("#locyaw").value)],
    every: Number($("#locevery").value) };
  try { await vw.api("/api/loc/start", b); $("#locmsg").textContent = "started"; refreshLocJobs(); } catch (e) { err(e); }
};
$("#locstop").onclick = () => { const j = locJobs.shown; if (j) vw.api("/api/loc/stop", { job: j }).then(refreshLocJobs, err); };
$("#lochide").onclick = () => vw.api("/api/loc/show", { job: locJobs.shown || "", on: false }).then((r) => { locJobs = r; renderLoc(); }, err);
$("#locframe").onclick = () => vw.api("/api/loc/frame", {}).catch(err);
// the 3D view: SLAM or Loc; follows the tab (Loc tab: Loc; Run, Map, Loops, CAD, GPU: SLAM), or the switch in the top bar
const SLAM_TABS = new Set(["run", "map", "loops", "cad", "gpu"]);
const setView3d = (v) => vw.api("/api/loc/view", { view: v }).then((r) => vw.seg($("#view3d"), r.view), err);
$("#view3d").addEventListener("change", () => {
  const v = vw.seg($("#view3d"));
  setView3d(v);
  if (v === "loc" && curTab() === "loc") locPreview();
});
vw.on("view3d", (r) => vw.seg($("#view3d"), r.view));
const curTab = () => { const b = document.querySelector(".vw-tabs [data-tab].on"); return b ? b.dataset.tab : ""; };
vw.onTab((name) => { if (SLAM_TABS.has(name) && vw.seg($("#view3d")) !== "slam") setView3d("slam"); });
vw.api("/api/loc/view").then((r) => vw.seg($("#view3d"), r.view), () => {});
const cm3 = (a) => a ? `${fmt(a[0], 2)} / ${fmt(a[1], 2)}${a.length > 2 ? ` / ${fmt(a[2], 1)}` : ""} cm` : "–";
function locLine(j) {
  const r = j.result || {};
  if (r.global_cm) return `vs truth: loc <b>${fmt(r.global_cm[0], 2)}</b> / ${fmt(r.global_cm[1], 2)} cm` +
    (r.slam_gt_cm ? ` · SLAM ${fmt(r.slam_gt_cm[0], 2)} / ${fmt(r.slam_gt_cm[1], 2)} cm` : "") + ` · lost ${fmt(r.lost_pct, 1)} %`;
  if (r.vs_slam_cm) return `vs SLAM <b>${fmt(r.vs_slam_cm[0], 2)}</b> / ${fmt(r.vs_slam_cm[1], 2)} cm`;
  return j.status === "done" ? "no reference to score against" : "";
}
async function refreshLocJobs() {
  try { locJobs = await vw.api("/api/loc/jobs"); } catch { return; }
  renderLoc();
  if (locJobs.jobs.some((j) => j.status === "running")) { if (!locPoll) locPoll = setInterval(refreshLocJobs, 1000); }
  else if (locPoll) { clearInterval(locPoll); locPoll = null; }
}
function renderLoc() {
  const jobs = locJobs.jobs || [], shown = locJobs.shown;
  $("#locjobs tbody").innerHTML = jobs.length ? jobs.map((j) => {
    const st = j.status === "running" ? `${Math.round(100 * j.k / Math.max(1, j.n))}%` : j.status;
    return `<tr class="${shown === j.id ? "sel" : ""}"><td style="white-space: normal">
      <div><b>${j.method}</b>${j.preset ? ` (${j.preset})` : ""} · ${j.log} <span class="vw-hint">on</span> ${j.map_name || j.map}</div>
      <div class="vw-hint">${j.id} · <b>${st}</b>${j.error ? ` · <span style="color:#dc2626">${j.error}</span>` : ""}</div>
      <div>${locLine(j)}</div>
      <div class="vw-row"><button class="vw-btn small" data-show="${j.id}">${shown === j.id ? "Shown" : "Show"}</button>
        ${j.status === "running" ? `<button class="vw-btn small danger" data-stop="${j.id}">Stop</button>` : `<button class="vw-btn small ghost" data-del="${j.id}" title="delete this localization run's files">Delete</button>`}</div></td></tr>`;
  }).join("") : `<tr><td class="vw-hint">no localization runs yet</td></tr>`;
  for (const b of $("#locjobs").querySelectorAll("button[data-show]")) b.onclick = () => vw.api("/api/loc/show", { job: b.dataset.show, on: true }).then((r) => { locJobs = r; renderLoc(); }, err);
  for (const b of $("#locjobs").querySelectorAll("button[data-stop]")) b.onclick = () => vw.api("/api/loc/stop", { job: b.dataset.stop }).then(refreshLocJobs, err);
  for (const b of $("#locjobs").querySelectorAll("button[data-del]")) b.onclick = () => { if (confirm("Delete this localization run?")) vw.api("/api/loc/delete", { job: b.dataset.del }).then((r) => { locJobs = r; renderLoc(); }, err); };
  const j = jobs.find((x) => x.id === shown);
  $("#loccard").style.display = j ? "" : "none";
  if (!j) return;
  $("#locshown").textContent = `${j.method} · ${j.log} · ${j.map_name || j.map}`;
  $("#locbar").style.width = `${Math.round(100 * (j.status === "running" ? j.k / Math.max(1, j.n) : 1))}%`;
  $("#locprog").textContent = j.status === "running" ? `scan ${j.k.toLocaleString()} of ${j.n.toLocaleString()} · ${fmt(j.elapsed, 0)} s`
    : `${j.status} · ${j.n.toLocaleString()} scans · ${fmt(j.elapsed, 0)} s`;
  $("#loclayers").innerHTML = Object.entries(LOC_LAYERS).filter(([k]) => k !== "parts" || j.method === "amcl").filter(([k]) => k !== "gt" || j.gt).map(([k, [c, label]]) =>
    `<label class="vw-switch" style="display: inline-block; margin-right: 10px"><input type="checkbox" data-layer="${k}" ${locJobs.layers[k] ? "checked" : ""}>
     <span style="display: inline-block; width: 14px; height: 4px; background: ${c}; vertical-align: middle; margin-right: 4px"></span>${label}</label>`).join("");
  for (const i of $("#loclayers").querySelectorAll("input[data-layer]")) i.onchange = () => vw.api("/api/loc/layers", { layers: { [i.dataset.layer]: i.checked } }).then((r) => { locJobs = r; renderLoc(); }, err);
  vw.seg($("#loccolour"), locJobs.colour || "error");
  locAnalysis(j);
  const r = j.result || {}, row = (a, b) => `<tr><td>${a}</td><td>${b}</td></tr>`;
  const init = j.init ? `(${fmt(j.init[0], 2)}, ${fmt(j.init[1], 2)}, ${fmt(j.init[2], 1)}°) · ${j.init_mode}` : "–";
  $("#locstats").innerHTML = [
    row("start pose", init),
    j.gt ? "" : row("ground truth", `<span class="vw-hint">${j.gt_note || "none"}</span>`),
    r.global_cm ? row("localization vs truth p50 / p95 / max", cm3(r.global_cm)) : "",
    r.slam_gt_cm ? row("SLAM trajectory vs truth", cm3(r.slam_gt_cm)) : "",
    r.yaw_deg ? row("heading error p50 / p95", `${fmt(r.yaw_deg[0], 3)} / ${fmt(r.yaw_deg[1], 3)}°`) : "",
    r.lost_pct != null ? row("lost (> 0.5 m)", `${fmt(r.lost_pct, 1)} %`) : "",
    r.aligned_cm ? row("after a rigid fit p50 / p95", cm3(r.aligned_cm)) : "",
    r.rel1s_cm ? row("relative, 1 s p50 / p95", cm3(r.rel1s_cm)) : "",
    r.vs_slam_cm ? row("localization vs SLAM trajectory", cm3(r.vs_slam_cm)) : "",
    r.ms_p50 != null ? row("time per scan p50 / p99", `${fmt(r.ms_p50, 1)} / ${fmt(r.ms_p99, 1)} ms`) : "",
    r.ms_per_update_p50 != null ? row("AMCL update p50", `${fmt(r.ms_per_update_p50, 1)} ms · ${r.updates} updates · ${fmt(r.particles_p50, 0)} particles`) : "",
    r.lost != null ? row("scans that kept the prediction", r.lost) : "",
    r.wall_s != null ? row("wall time", `${fmt(r.wall_s, 1)} s`) : "",
  ].join("");
}
vw.on("loc", refreshLocJobs);
// ---- analysis of the shown run: three comparisons, the error over time, the off segments; other runs to compare ----
let anaKey = "", ANA = null;
const REFNAME = { truth: "ground truth", slam: "the map's SLAM trajectory" };
const ANA_COLS = [["loc_truth", "loc vs truth", "#2563eb"], ["slam_truth", "SLAM vs truth", "#f47230"], ["loc_slam", "loc vs SLAM", "#7c3aed"]];
$("#loccolour").addEventListener("change", () => vw.api("/api/loc/layers", { colour: vw.seg($("#loccolour")) }).then((r) => { locJobs = r; }, err));
async function locAnalysis(j) {
  const show = j && j.status === "done";
  $("#locanacard").style.display = $("#loccmpcard").style.display = show ? "" : "none";
  if (!show) { anaKey = ""; return; }
  const key = j.id + "|" + (locJobs.compare || []).join(",");
  if (key === anaKey) return;
  anaKey = key;
  try { [ANA, CMP] = await Promise.all([vw.api(`/api/loc/analysis?job=${encodeURIComponent(j.id)}`), vw.api(`/api/loc/compare?job=${encodeURIComponent(j.id)}`)]); }
  catch (e) { $("#locana").innerHTML = `<tr><td class="vw-hint">${e.message || e}</td></tr>`; return; }
  renderAnalysis(); renderCompare();
}
let CMP = null;
function renderAnalysis() {
  const A = ANA, T = A.table;
  $("#locanaref").textContent = A.primary ? `reference: ${REFNAME[A.primary]}` : "no reference";
  const cols = ANA_COLS.filter(([k]) => T[k]);
  if (!cols.length) { $("#locana").innerHTML = `<tr><td class="vw-hint">nothing to compare with: the log has no ground truth and is not the map's own log</td></tr>`; }
  else {
    const R = [["median", "p50_cm", 2, " cm"], ["p95", "p95_cm", 2, " cm"], ["max", "max_cm", 1, " cm"], ["RMSE", "rmse_cm", 2, " cm"],
      ["> 10 cm", "over10_pct", 1, " %"], ["> 30 cm", "over30_pct", 1, " %"], ["heading p50", "yaw_p50_deg", 3, "°"], ["heading p95", "yaw_p95_deg", 2, "°"],
      ["relative 1 s p50", "rel1s_p50_cm", 2, " cm"], ["poses compared", "n", 0, ""]];
    $("#locana").innerHTML = `<thead><tr><th class="l"></th>${cols.map(([, h, c]) => `<th><span style="color:${c}">■</span> ${h}</th>`).join("")}</tr></thead><tbody>` +
      R.map(([lab, k, d, u]) => `<tr><td class="l">${lab}</td>${cols.map(([c]) => `<td>${T[c][k] == null ? "–" : fmt(T[c][k], d) + u}</td>`).join("")}</tr>`).join("") +
      (A.lost != null ? `<tr><td class="l">scans lost / rescued</td><td>${A.lost} / ${A.rescued}</td>${cols.slice(1).map(() => "<td></td>").join("")}</tr>` : "") + "</tbody>";
  }
  // the error over time
  const S = A.series, series = [], prim = A.primary ? `loc_${A.primary}` : null, pos = (v) => Math.max(v, 0.05);
  if (prim && S[prim]) series.push({ name: "max per bin", color: "#93c5fd", xs: S[prim].t, ys: S[prim].max.map(pos), width: 1 });
  for (const [k, name, color] of ANA_COLS) if (S[k]) series.push({ name: name + " (median per bin)", color, xs: S[k].t, ys: S[k].p50.map(pos), width: 2, dash: k === "loc_slam" && prim !== "loc_slam" ? [4, 3] : undefined });
  const cv = $("#locplot");
  if (series.length) vw.plot(cv, series, { xlabel: "s", ylabel: "cm", ylog: true, hline: [{ y: 30, color: "#dc2626", label: "30 cm" }] });
  // the off segments
  $("#locsegshead").textContent = A.primary ? `off segments (> 30 cm from ${REFNAME[A.primary]}): ${A.n_segments || 0}${(A.n_segments || 0) > A.segments.length ? `, the worst ${A.segments.length}` : ""}` : "";
  $("#locsegs").innerHTML = A.segments.length ? `<thead><tr><th class="l">time s</th><th>scans</th><th>max</th><th class="l">kind</th><th></th></tr></thead><tbody>` +
    A.segments.map((g, i) => `<tr title="${g.fit_p50 != null ? `fit p50 ${fmt(g.fit_p50, 2)}, min ${fmt(g.fit_min, 2)}, lost ${g.lost}` : ""}"><td class="l">${fmt(g.from_s, 1)}–${fmt(g.to_s, 1)}</td>
      <td>${g.scans[1] - g.scans[0] + 1}</td><td>${fmt(g.max_cm, 0)} cm</td><td class="l">${g.kind || ""}</td>
      <td><button class="vw-btn small" data-seg="${i}" title="the 3D view on the worst pose of this segment">go</button></td></tr>`).join("") + "</tbody>"
    : `<tr><td class="vw-hint">${A.primary ? "none: within 30 cm everywhere" : ""}</td></tr>`;
  for (const b of $("#locsegs").querySelectorAll("button[data-seg]")) b.onclick = () => {
    const g = A.segments[Number(b.dataset.seg)];
    vw.api("/api/loc/focus", { x: (g.x + g.ref_x) / 2, y: (g.y + g.ref_y) / 2, span: Math.max(12, 3 * g.max_cm / 100) }).catch(err);
  };
}
function renderCompare() {
  const C = CMP, rows = C.rows;
  if (!rows.length) { $("#loccmp").innerHTML = ""; return; }
  $("#loccmp").innerHTML = `<thead><tr><th></th><th class="l">run</th><th>p50</th><th>p95</th><th>max</th><th>&gt; 30 cm</th><th>lost</th><th>s</th></tr></thead><tbody>` +
    rows.map((r) => {
      const m = r.m || {}, col = C.colours[r.id];
      return `<tr class="${r.shown ? "sel" : ""}"><td>${r.shown ? "" : `<input type="checkbox" data-cmp="${r.id}" ${r.compared ? "checked" : ""}>`}</td>
        <td class="l">${col ? `<span style="color:${col}">■</span> ` : r.shown ? `<span style="color:#2563eb">■</span> ` : ""}<b>${r.method}</b>${r.preset ? ` (${r.preset})` : ""}<div class="vw-hint">${r.id.slice(0, 15)} · vs ${r.ref ? REFNAME[r.ref] : "–"}</div></td>
        <td>${fmt(m.p50_cm, 2)}</td><td>${fmt(m.p95_cm, 1)}</td><td>${fmt(m.max_cm, 0)}</td><td>${fmt(m.over30_pct, 1)} %</td>
        <td>${r.lost ?? "–"}</td><td>${fmt(r.wall_s, 0)}</td></tr>`;
    }).join("") + "</tbody>";
  for (const i of $("#loccmp").querySelectorAll("input[data-cmp]")) i.onchange = () => {
    const ids = [...$("#loccmp").querySelectorAll("input[data-cmp]:checked")].map((x) => x.dataset.cmp);
    vw.api("/api/loc/compare", { jobs: ids }).then((r) => { locJobs = r; anaKey = ""; renderLoc(); }, err);
  };
}
vw.onTab((name) => { if (name === "loc") loadLoc(); });

// ---- LIO tab: a lidar-inertial recording (or a bag) replayed over fastmq, shown live -----------------------------------
let LIOSRC = null, lioPoll = null, lioState = null;
const LIO_LAYERS = { scan: "current scan", accumulated: "kept scans", path: "odometry path", axes: "robot axes" };
const LIO_LAYERS_RUN = { scan: "registered scan", accumulated: "map", path: "trajectory", wheel: "wheel odometry", axes: "body axes" };
const FLAG_INFO = { degenerate: "weakest translation direction < 2 % of the strongest", few_matches: "< 50 plane matches",
  imu_gap: "IMU gap > 50 ms", diverging: "speed, biases or gravity out of range", slow: "processing longer than the scan period", no_points: "scan skipped: no points" };
async function loadLio() {
  try { LIOSRC = await vw.api("/api/lio/sources"); } catch (e) { $("#lioabout").textContent = e.message || e; return; }
  const sel = $("#liosrc"), cur = sel.value;
  const rec = LIOSRC.recordings.map((r) => `<option value="${r.path}">${r.name}${r.error ? " (broken)" : ` · ${fmt(r.duration, 0)} s`}</option>`).join("");
  const bag = LIOSRC.bags.map((b) => `<option value="${b.path}">${b.name}${b.converted ? " (converted)" : ""} · live bag</option>`).join("");
  sel.innerHTML = (rec ? `<optgroup label="recordings (LID1, replayed by loader3d)">${rec}</optgroup>` : "") +
    (bag ? `<optgroup label="bags (played live, or convert first)">${bag}</optgroup>` : "") || `<option value="">nothing in ${LIOSRC.data_dir}</option>`;
  if (cur && [...sel.options].some((o) => o.value === cur)) sel.value = cur;
  $("#liodata").textContent = LIOSRC.data_dir;
  const fe = LIOSRC.front_ends.lio_ref, cfg = $("#liocfg"), cc = cfg.value;
  $("#liofront").querySelector('option[value="lio_ref"]').disabled = !fe.available;
  cfg.innerHTML = fe.configs.map((c) => `<option>${c}</option>`).join("");
  if (cc && fe.configs.includes(cc)) cfg.value = cc;
  cfg.style.display = $("#liofront").value === "lio_ref" ? "" : "none";
  renderRuns(LIOSRC.runs);
  lioAbout();
}
$("#liofront").onchange = () => { $("#liocfg").style.display = $("#liofront").value === "lio_ref" ? "" : "none"; };
function renderRuns(runs) {
  const cur = lioState && lioState.run ? lioState.run.id : "";
  $("#lioruns").innerHTML = "<thead><tr><th>run</th><th>source</th><th>scans</th><th>ms</th><th>flags</th><th></th></tr></thead><tbody>" +
    (runs.map((r) => `<tr class="${r.id === cur ? "sel" : ""}"><td title="${r.id}">${r.id.slice(0, 15)}${r.finished ? "" : " <span class='vw-pill warn'>open</span>"}${r.stopped ? " <span class='vw-pill'>stopped</span>" : ""}</td>` +
      `<td>${(r.source || "").split("/").pop()}<br><span class="vw-hint">${r.front} · ${r.config || ""}</span></td><td>${r.scans ?? "–"}${r.skipped ? ` (+${r.skipped} skipped)` : ""}</td>` +
      `<td>${fmt(r.mean_ms, 1)}</td><td>${Object.entries(r.flags || {}).map(([k, v]) => `<span class="vw-pill warn" title="${FLAG_INFO[k] || ""}">${k} ${v}</span>`).join(" ") || "<span class='vw-pill ok'>none</span>"}</td>` +
      `<td><button class="vw-btn small" data-run="${r.id}">Show</button></td></tr>`).join("") || `<tr><td colspan="6" class="vw-hint">no runs yet: play a recording with the lio_ref front end</td></tr>`) + "</tbody>";
  for (const b of $("#lioruns").querySelectorAll("button[data-run]")) b.onclick = () =>
    vw.api("/api/lio/run", { id: b.dataset.run }).then((r) => { lioState = r; lioCursorSet = false; renderLio(); }, err);
}
let lioCursorSet = false;
$("#liocursor").oninput = () => {
  const i = Number($("#liocursor").value);
  lioCursorSet = i >= 0;
  vw.api("/api/lio/cursor", { i }).then((r) => { lioState = r; renderLio(); }, err);
};
$("#liocursor_off").onclick = () => { lioCursorSet = false; vw.api("/api/lio/cursor", { i: -1 }).then((r) => { lioState = r; renderLio(); }, err); };
function lioSel() {
  const v = $("#liosrc").value;
  return LIOSRC && (LIOSRC.recordings.find((r) => r.path === v) || LIOSRC.bags.find((b) => b.path === v));
}
function lioAbout() {
  const s = lioSel(), isBag = s && LIOSRC.bags.includes(s);
  $("#lioconvert").style.display = isBag ? "" : "none";
  const job = isBag && LIOSRC.jobs.find((j) => j.bag === s.path);
  $("#liojob").textContent = job ? (job.status === "running" ? "converting…" : job.status === "done" ? `done in ${fmt(job.result.convert_s, 1)} s` : `failed: ${job.error}`) : "";
  if (!s) { $("#lioabout").textContent = ""; return; }
  if (isBag) { $("#lioabout").innerHTML = `bag, ${(s.size / 1e6).toFixed(1)} MB${s.converted ? " · a recording of it exists" : ""}: played live (decoded on the fly), or convert it`; return; }
  if (s.error) { $("#lioabout").textContent = s.error; return; }
  const L = s.lidar || {}, I = s.imu || {}, O = s.odom || {};
  $("#lioabout").innerHTML = [
    `${fmt(s.duration, 1)} s · ${(s.size / 1e6).toFixed(1)} MB · from ${(s.source || "").split("/").pop()}`,
    `lidar ${s.topics ? s.topics.lidar : ""}: ${L.count} frames, ${fmt(L.rate_hz, 1)} Hz, ${L.points_per_frame_median} points, sweep ${fmt(1000 * (L.sweep_span_s_median || 0), 0)} ms`,
    I.count ? `IMU: ${fmt(I.rate_hz, 0)} Hz, largest gap ${fmt(1000 * I.gap_max_s, 0)} ms, |acc| ${fmt(I.acc_norm_mean, 2)} m/s²` : "no IMU",
    O.count ? `wheel odometry: ${fmt(O.rate_hz, 1)} Hz` : "no wheel odometry",
  ].join("<br>");
}
$("#liosrc").onchange = lioAbout;
$("#liorefresh").onclick = loadLio;
$("#lioconvert").onclick = async () => {
  try { await vw.api("/api/lio/convert", { bag: $("#liosrc").value }); $("#liojob").textContent = "converting…"; } catch (e) { err(e); return; }
  const t = setInterval(async () => { await loadLio(); const s = lioSel(), j = s && LIOSRC.jobs.find((x) => x.bag === s.path); if (!j || j.status !== "running") clearInterval(t); }, 1000);
};
$("#lioplay").onclick = async () => {
  try {
    lioState = await vw.api("/api/lio/play", { source: $("#liosrc").value, speed: Number($("#liospeed").value), front: $("#liofront").value, config: $("#liocfg").value });
    lioCursorSet = false; renderLio(); lioStartPoll();
  } catch (e) { err(e); }
};
$("#liopause").onclick = () => vw.api("/api/lio/ctl", { cmd: lioState && lioState.paused ? "resume" : "pause" }).then((r) => { lioState = r; renderLio(); }, err);
$("#liostop").onclick = () => vw.api("/api/lio/ctl", { cmd: "stop" }).then((r) => { lioState = r; renderLio(); }, err);
$("#liospeed").onchange = () => { if (lioState && lioState.running) vw.api("/api/lio/ctl", { cmd: "speed", value: Number($("#liospeed").value) }).catch(err); };
$("#lioframe_btn").onclick = () => vw.api("/api/loc/frame", {}).catch(err);
const lioDisp = (b) => vw.api("/api/lio/display", b).then((r) => { lioState = r; renderLio(); }, err);
$("#liocolour").addEventListener("change", () => lioDisp({ colour: vw.seg($("#liocolour")) }));
$("#lioframe").addEventListener("change", () => lioDisp({ frame: vw.seg($("#lioframe")) }));
$("#lioacc_n").onchange = (e) => lioDisp({ accumulate: Number(e.target.value) });
$("#liops").onchange = (e) => lioDisp({ point_size: Number(e.target.value) });
function lioStartPoll() { if (!lioPoll) lioPoll = setInterval(refreshLio, 300); }
async function refreshLio() {
  try { lioState = await vw.api("/api/lio/state"); } catch { return; }
  renderLio();
  if (!lioState.running && lioPoll && (lioState.ended || !lioState.source)) {
    clearInterval(lioPoll); lioPoll = null;
    if (lioState.run) vw.api("/api/lio/runs").then(renderRuns, () => {});  // the finished run in the list
  }
}
function renderLio() {
  const s = lioState;
  if (!s) return;
  const d = s.display;
  vw.seg($("#liocolour"), d.colour); vw.seg($("#lioframe"), d.frame);
  $("#lioacc_n").value = d.accumulate; $("#liops").value = d.point_size;
  const front = s.run ? (s.front === "run" ? "run" : "lio_ref") : "none";
  $("#liolayers").innerHTML = Object.entries(s.run ? LIO_LAYERS_RUN : LIO_LAYERS).map(([k, label]) =>
    `<label class="vw-switch" style="margin-right: 10px"><input type="checkbox" data-l="${k}" ${d.layers[k] ? "checked" : ""}> ${label}</label>`).join("");
  for (const i of $("#liolayers").querySelectorAll("input[data-l]")) i.onchange = () => lioDisp({ layers: { [i.dataset.l]: i.checked } });
  $("#liopause").innerHTML = s.paused ? "&#9654; Resume" : "&#10074;&#10074; Pause";
  $("#liobar").style.width = `${Math.round(100 * (s.progress || 0))}%`;
  const state = !s.source ? "stopped" : s.ended ? "ended" : s.paused ? "paused" : s.running ? "playing" : "stopped";
  $("#lioprog").textContent = front === "run" ? `run ${s.run.id} (from its folder) · ${s.source.name}` : s.source ? `${state} · ${s.source.name}${s.source.live_bag ? " (live bag)" : ""}${front === "lio_ref" ? " · lio_ref" : ""} · ${fmt(s.data_s, 1)}${s.duration > 0 ? ` / ${fmt(s.duration, 1)}` : ""} s` +
    (s.speed_achieved ? ` · ${fmt(s.speed_achieved, 2)}× real time` : "") : "–";
  $("#lioimucard").style.display = s.run ? "none" : "";
  $("#liosensoropts").style.display = s.run ? "none" : "";
  renderLioRun(s);
  const row = (a, b) => `<tr><td>${a}</td><td>${b}</td></tr>`, m = s.meta || {};
  $("#liostats").innerHTML = s.run ? [
    row("registered scans", `${s.frames} received${s.run.summary ? ` of ${s.run.summary.scans_processed}` : ""} · ${fmt(s.lidar_hz, 1)} Hz`),
    row("wheel odometry", `${s.odom_n || s.run.info.recorded?.wheel || 0} messages`),
    row("latency", s.latency_ms != null ? `${fmt(s.latency_ms, 1)} ms (published → received)` : "–"),
    row("run folder", `<span class="vw-hint">${s.run.dir}</span>`),
  ].join("") : [
    row("lidar frames", `${s.frames} · ${s.points.toLocaleString()} points · ${fmt(s.lidar_hz, 1)} Hz`),
    row("sweep span", `${fmt(1000 * s.sweep_span_s, 0)} ms (per-point time: ${(m.point_time_field || []).join(", ") || "–"})`),
    row("IMU", `${s.imu_n} samples · ${fmt(s.imu_hz, 0)} Hz · largest gap ${fmt(1000 * s.imu_gap_max_s, 1)} ms`),
    row("wheel odometry", `${s.odom_n} messages`),
    row("latency", s.latency_ms != null ? `${fmt(s.latency_ms, 1)} ms (published → drawn)` : "–"),
    m.topics ? row("topics", `${m.topics.lidar} · ${m.topics.imu || "–"} · ${m.topics.odom || "–"}`) : "",
    m.frames ? row("frames", `lidar ${m.frames.lidar} · IMU ${m.frames.imu || "–"} · base ${(m.extrinsics || {}).base_frame || "–"}`) : "",
  ].join("");
  const S = s.imu_series;
  if (S && S.t.length > 2) {
    vw.plot($("#lioimu"), [{ name: "gyro x", color: "#dc2626", xs: S.t, ys: S.gx }, { name: "gyro y", color: "#16a34a", xs: S.t, ys: S.gy },
      { name: "gyro z", color: "#2563eb", xs: S.t, ys: S.gz }], { xlabel: "s", ylabel: "rad/s" });
    vw.plot($("#lioacc"), [{ name: "|acc|", color: "#7c3aed", xs: S.t, ys: S.acc }], { xlabel: "s", ylabel: "m/s²", hline: [{ y: 9.81, color: "#9ca3af", label: "g" }] });
  }
}
function renderLioRun(s) {
  const R = s.run, show = !!R;
  $("#liorefcard").style.display = show ? "" : "none";
  $("#liodiagcard").style.display = show ? "" : "none";
  if (!show) return;
  const row = (a, b) => `<tr><td>${a}</td><td>${b}</td></tr>`, v3 = (a, k = 1, d = 2) => a.map((x) => fmt(k * x, d)).join(", ");
  const D = R.cursor_diag || R.last, deg = 180 / Math.PI;
  $("#liorefsub").textContent = R.cursor_diag ? `scan ${R.cursor_diag.seq} at ${fmt(R.cursor_diag.t, 2)} s` : (s.front === "run" ? "the last scan" : "live: the latest scan");
  $("#lioflags").innerHTML = Object.keys(FLAG_INFO).map((k) => R.flags[k] ? `<span class="vw-pill ${k === "diverging" || k === "degenerate" ? "bad" : "warn"}" title="${FLAG_INFO[k]}">${k} ${R.flags[k]}</span>` : "").join("") ||
    `<span class="vw-pill ok">no warnings in ${R.n} scans</span>`;
  const W = R.wheel_check, M = R.mean, S = R.summary;
  $("#liorefstats").innerHTML = [
    row("scans", `${R.processed} processed${R.skipped ? `, ${R.skipped} skipped` : ""} · ${R.scans_recorded} recorded · map ${R.map_points.toLocaleString()} voxels (0.2 m)`),
    row("mean", `${fmt(M.total_ms, 2)} ms per scan · ${fmt(M.effective, 0)} matches · residual ${fmt(M.res_mm, 1)} mm`),
    D ? row("this scan", `${fmt(D.ms.total, 2)} ms (IMU ${fmt(D.ms.imu, 2)} · down ${fmt(D.ms.down, 2)} · update ${fmt(D.ms.update, 2)} · map ${fmt(D.ms.map, 2)}) · period ${fmt(1000 * D.period_s, 0)} ms`) : "",
    D ? row("points", `${D.points_in} in → ${D.points_down} down → ${D.effective} matched · ikd-Tree ${D.map_points.toLocaleString()} · IMU ${D.imu_samples} (gap ${fmt(1000 * D.imu_gap_max, 1)} ms)`) : "",
    D ? row("information", `translation ${v3(D.info_t, 1, 0)} · rotation ${v3(D.info_r, 1, 0)}`) : "",
    D ? row("position", `${v3(D.p)} m · σ ${v3(D.sigma_p, 100, 2)} cm`) : "",
    D ? row("attitude", `roll ${fmt(deg * D.rpy[0], 2)}° · pitch ${fmt(deg * D.rpy[1], 2)}° · yaw ${fmt(deg * D.rpy[2], 1)}° · σ ${v3(D.sigma_r, deg, 3)}°`) : "",
    D ? row("velocity", `${v3(D.v)} m/s`) : "",
    D ? row("biases", `gyro ${v3(D.bg, 1, 4)} rad/s · acc ${v3(D.ba, 1, 3)} m/s² · |g| ${fmt(D.grav_norm, 3)}`) : "",
    W ? row("vs wheel odometry", `path end gap ${fmt(W.gap_m, 3)} m · net ${fmt(W.front_end_m, 2)} m (lio_ref) vs ${fmt(W.wheel_m, 2)} m (wheels): a sanity check, not accuracy`) : "",
    S ? row("lio_ref", `${S.scans_processed} scans · ${fmt(S.mean_ms, 2)} ms mean · dropped: odom ${S.odom_dropped}, scan ${S.scan_dropped}, diag ${S.diag_dropped}`) : "",
  ].join("");
  // the cursor
  const cur = $("#liocursor");
  cur.max = Math.max(0, R.n - 1);
  if (R.cursor != null) cur.value = R.cursor; else if (!lioCursorSet) cur.value = -1;
  $("#liocursor_t").textContent = R.cursor_diag ? `#${R.cursor} · ${fmt(R.cursor_diag.t, 2)} s` : "latest";
  // the timeline
  const T = s.diag_series;
  if (T && T.t.length > 1) {
    const ct = R.cursor_diag ? R.cursor_diag.t : null;
    const vline = (ys) => { if (ct == null) return []; const f = ys.filter((y) => y != null && isFinite(y)); return f.length ? [{ name: "cursor", color: "#ec4899", xs: [ct, ct], ys: [Math.min(...f), Math.max(...f)], width: 2 }] : []; };
    const ms = [{ name: "total", color: "#111827", xs: T.t, ys: T.total_ms }, { name: "update", color: "#2563eb", xs: T.t, ys: T.update_ms },
      { name: "map", color: "#16a34a", xs: T.t, ys: T.map_ms }, { name: "IMU + down", color: "#a16207", xs: T.t, ys: T.imu_ms },
      { name: "period", color: "#9ca3af", xs: T.t, ys: T.period_ms, dash: [4, 3] }];
    vw.plot($("#liod_ms"), ms.concat(vline(T.period_ms.concat(T.total_ms))), { xlabel: "s", ylabel: "ms", ylog: true, logmin: 0.05 });
    vw.plot($("#liod_eff"), [{ name: "matched", color: "#2563eb", xs: T.t, ys: T.effective }, { name: "downsampled", color: "#9ca3af", xs: T.t, ys: T.points_down }]
      .concat(vline(T.points_down.concat(T.effective))), { xlabel: "s", ymin: 0, hline: [{ y: 50, color: "#dc2626", label: "few" }] });
    vw.plot($("#liod_res"), [{ name: "residual", color: "#7c3aed", xs: T.t, ys: T.res_mm }].concat(vline(T.res_mm)), { xlabel: "s", ylabel: "mm", ymin: 0 });
    vw.plot($("#liod_info"), [{ name: "translation", color: "#2563eb", xs: T.t, ys: T.info_t_ratio }, { name: "rotation", color: "#16a34a", xs: T.t, ys: T.info_r_ratio }]
      .concat(vline([0, 1])), { xlabel: "s", ymin: 0, ymax: 1, hline: [{ y: 0.02, color: "#dc2626", label: "degenerate" }] });
    vw.plot($("#liod_sig"), [{ name: "σ position (cm)", color: "#ea580c", xs: T.t, ys: T.sigma_p_cm }, { name: "σ rotation (deg)", color: "#0891b2", xs: T.t, ys: T.sigma_r_deg }]
      .concat(vline(T.sigma_p_cm.concat(T.sigma_r_deg))), { xlabel: "s", ymin: 0 });
  }
  $("#liowarn").innerHTML = R.warnings.length ? "<tbody>" + R.warnings.slice().reverse().map((w) =>
    `<tr><td>${fmt(w.t, 2)} s</td><td>scan ${w.seq}</td><td>${w.flags.map((f) => `<span class="vw-pill warn" title="${FLAG_INFO[f] || ""}">${f}</span>`).join(" ")}</td></tr>`).join("") + "</tbody>" +
    (R.n_warnings > R.warnings.length ? `<tr><td colspan="3" class="vw-hint">the last ${R.warnings.length} of ${R.n_warnings}</td></tr>` : "")
    : `<tbody><tr><td class="vw-hint">none</td></tr></tbody>`;
}
vw.onTab((name) => { if (name === "lio") { loadLio(); if (vw.seg($("#view3d")) !== "lio") setView3d("lio"); refreshLio(); } });
loadLoc();  // the lists; the 3D view changes only when the Loc tab is open
