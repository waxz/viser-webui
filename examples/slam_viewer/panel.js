"use strict";
// The SLAM viewer's panel: everything goes through vw.api (JSON) and vw.on (server-sent events); Python draws the 3D view.
const $ = (s) => document.querySelector(s);
const KINDS = { ok: ["#16a34a", "accepted"], degen: ["#0891b2", "corridor match"], held: ["#d97706", "held (big)"],
  big: ["#dc2626", "confirmed big"], nb: ["#9ca3af", "rejected: neighbourhood"], degen_big: ["#9333ea", "corridor: too big"] };
let S = null, runs = [], loopsN = -1;
const fmt = (v, k = 0) => (v === null || v === undefined ? "–" : Number(v).toFixed(k));
const err = (e) => alert(e.message || e);

async function refreshRuns() {
  runs = await vw.api("/api/runs");
  const cur = S && S.run;
  $("#runs").innerHTML = runs.map((r) => `<div data-id="${r.id}" class="${r.id === cur ? "sel" : ""}"><span class="st ${r.status}">${r.status}</span>` +
    (r.framework === "cartographer" ? ` <span class="st fw">carto</span>` : "") + ` ${r.id}</div>`).join("") || `<div class="hint">no runs yet</div>`;
  for (const d of $("#runs").children) if (d.dataset.id) d.onclick = () => vw.api("/api/open", { run: d.dataset.id }).then(refreshRuns, err);
  controls();
}
function controls() {
  const cur = runs.find((r) => S && r.id === S.run), live = cur && cur.status === "running";
  const replaying = S && S.replay > 0 && !S.ended;
  $("#stopbtn").disabled = !(replaying || (live && !cur.external));
  $("#replaybtn").disabled = !cur;
  $("#modehint").textContent = !cur ? "select a run, or start one" : replaying ? `replaying ${cur.id} at ${S.replay}×` :
    live ? "live run (Stop ends it)" : `viewing ${cur.status} run (Replay plays it back)`;
}

vw.on("state", (s) => {
  S = s; controls();
  const e = s.prog;
  if (e) {
    const done = e.t - s.t0, all = s.t1 - s.t0;
    $("#pbar").style.width = `${(100 * (e.i + 1) / s.n).toFixed(1)}%`;
    $("#ptext").textContent = `${s.framework} · scan ${e.i + 1} / ${s.n} · log ${done.toFixed(0)} / ${all.toFixed(0)} s` +
      (s.replay ? ` · replay ${s.replay}×` : ` · running ${e.el.toFixed(0)} s`) + (s.ended ? " · end" : "") +
      ` · ${s.submaps} submaps · ${s.loops} loop events`;
  }
  const z = s.size, f = (v) => Number(v).toLocaleString("en-US", { maximumFractionDigits: 0 });
  $("#mapsize").innerHTML = !z ? "–" : `<b>${z.w.toFixed(1)} × ${z.h.toFixed(1)} m</b> (axis-aligned) · ${f(z.w * z.h)} m²<br>` +
    `smallest rectangle ${z.ow.toFixed(1)} × ${z.oh.toFixed(1)} m (rotated ${z.oa}°)<br>explored ≈ <b>${f(z.explored)} m²</b> · path ${f(z.path)} m`;
  const st = s.stats, rows = [["keyframes", st.kf], ["submaps", st.submaps], ["loops accepted", st.loops], ["candidates searched", st.cands],
    ["rejected: score", st.rej_score], ["rejected: ambiguous", st.rej_ambiguous], ["corridor matches kept", st.degen_kept],
    ["big held", st.big_held], ["big confirmed", st.big_confirmed], ["big rejected (neighbourhood)", st.big_rej_nb],
    ["loop search s", st.loop_s], ["optimiser s", st.opt_s]];
  $("#stats").innerHTML = rows.filter((r) => r[1] !== undefined).map(([k, v]) => `<tr><td>${k}</td><td>${v}</td></tr>`).join("");
  for (const i of $("#legend").querySelectorAll("input")) i.checked = !!s.display.show[i.dataset.k];
});
vw.on("loops", (rows) => {
  $("#loopsum").textContent = `${rows.length} newest`;
  $("#looptab tbody").innerHTML = rows.map((L) => `<tr data-n="${L.n}" class="${S && L.n === S.sel ? "sel" : ""}"><td><i class="dot" style="background:${(KINDS[L.k] || ["#000"])[0]}"></i>${L.k}</td>` +
    `<td>${L.src}</td><td>${L.i ?? "–"}</td><td>${fmt(L.t)}</td><td>${fmt(L.cm)}</td><td>${fmt(L.dth, 1)}</td></tr>`).join("");
  for (const tr of $("#looptab tbody").querySelectorAll("tr")) tr.onclick = () => vw.api("/api/select", { n: Number(tr.dataset.n) }).catch(err);
});

$("#legend").innerHTML = Object.entries(KINDS).map(([k, [c, lab]]) => `<span><input type="checkbox" data-k="${k}"><i class="dot" style="background:${c}"></i>${lab}</span>`).join("");
for (const i of $("#legend").querySelectorAll("input")) i.onchange = () => vw.api("/api/display", { show: { [i.dataset.k]: i.checked } }).catch(err);
for (const b of $("#views").querySelectorAll("button")) b.onclick = () => vw.api("/api/view", { view: b.dataset.v }).catch(err);
$("#colour").onchange = (e) => vw.api("/api/display", { colour: e.target.value }).catch(err);
$("#psize").onchange = (e) => vw.api("/api/display", { point_size: Number(e.target.value) }).catch(err);
$("#twidth").onchange = (e) => vw.api("/api/display", { traj_width: Number(e.target.value) }).catch(err);
$("#showscan").onchange = (e) => vw.api("/api/display", { scan: e.target.checked }).catch(err);
$("#replaybtn").onclick = () => S && S.run && vw.api("/api/open", { run: S.run, speed: Number($("#speed").value) }).catch(err);
$("#stopbtn").onclick = () => vw.api("/api/stop", {}).then(refreshRuns, err);
$("#scorebtn").onclick = async () => {
  try {
    const s = await vw.api("/api/score"), r = s.relations, gt = s.ground_truth;
    $("#score").innerHTML = (r ? `relations <b>${r.mean_cm.toFixed(1)} cm</b>, ${r.mean_deg.toFixed(2)}° · revisits within 1 m ${r.revisits_within_1m_pct.toFixed(1)}%` : "") +
      (gt ? ` ATE <b>${gt.ate_rigid_cm_rmse.toFixed(1)} cm</b>` : "");
  } catch (e) { $("#score").textContent = e.message; }
};
$("#startbtn").onclick = async () => {
  const fw = document.querySelector('input[name="fw"]:checked').value;
  const flags = [...$("#flags").querySelectorAll("input:checked")].map((i) => i.value);
  try {
    await vw.api("/api/start", { dataset: $("#ds").value, framework: fw, flags: fw === "ours" ? flags : [], params: {},
                                 label: $("#label").value || "run", segments: $("#segments").value.trim() });
    refreshRuns();
  } catch (e) { err(e); }
};

(async function init() {
  const ds = await vw.api("/api/datasets");
  $("#ds").innerHTML = ds.map((d) => `<option>${d.name}</option>`).join("");
  S = await vw.api("/api/state");
  await refreshRuns();
  setInterval(refreshRuns, 5000);
})();
