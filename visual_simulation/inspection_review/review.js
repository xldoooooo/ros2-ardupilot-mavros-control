// Offline record navigation. A frame block contains identities and local URLs only.
"use strict";

const by = id => document.getElementById(id);
const esc = x => String(x ?? "—").replace(/[&<>"']/g, c => ({"&":"&amp;", "<":"&lt;", ">":"&gt;", '"':"&quot;", "'":"&#39;"}[c]));
const num = (x, n = 2) => Number.isFinite(x) ? x.toFixed(n) : "—";
const faceName = key => ({north:"北面", south:"南面"})[key] || key;
const farmName = key => ({fuyang:"富阳", jiande:"建德"})[key] || key;
const lensName = key => ({down:"下视", gimbal_left:"左云台", gimbal_right:"右云台", gimbal:"云台"})[key] || "相机";
const tag = (text, kind) => `<span class="status ${kind}">${esc(text)}</span>`;
const link = (url, title) => url ? `<a href="${esc(url)}" target="_blank" rel="noopener">${esc(title)} ↗</a>` : "—";
const jump = t => Number.isFinite(t) ? `<button class="jump" data-time="${t}">${num(t, 3)} s</button>` : "—";
const unique = list => [...new Set(list.filter(v => v != null))];
const empty = message => `<p class="empty">${esc(message)}</p>`;
const time = t => Number.isFinite(t) ? `${String(Math.floor(t/60)).padStart(2,"0")}:${(t%60).toFixed(3).padStart(6,"0")}` : "—";
const nav = key => Number(by(key).value);
let catalog, record, sortie, runID, tab, cameraIDs, selected, position, trace, revision = 0;
let openingLink;

// Cache only a few time ranges. A late load must never repaint a different selection.
const chunks = new Map(), loading = new Map();
function file(path) {
  if (!loading.has(path)) {
    const script = document.createElement("script");
    const pending = new Promise((resolve,reject) => {
      script.src = path;
      script.onload = resolve;
      script.onerror = () => reject(Error(`缺少索引文件 ${path}`));
      document.head.append(script);
    }).finally(() => { loading.delete(path); script.remove(); });
    loading.set(path, pending);
  }
  return loading.get(path);
}
function reviewChunk(id, block, rows) {
  if (id !== runID) return;
  if (chunks.size >= 4) chunks.delete(chunks.keys().next().value);
  chunks.set(block, rows);
}
async function block(i) {
  if (!chunks.has(i)) await file(`run-${runID}/frames-${i}.js`);
  return chunks.get(i);
}
function notice(error) {
  by("notice").hidden = false;
  by("notice").textContent = "索引载入失败 · " + error.message;
}
function options(id, entries, first) {
  by(id).innerHTML = (first ? `<option value="">${esc(first)}</option>` : "") +
    entries.map(([k,v]) => `<option value="${esc(k)}">${esc(v)}</option>`).join("");
}
function reviewCatalog(entries) {
  catalog = entries;
  options("farm", unique(entries.map(e => e.farm)).map(f => [f, farmName(f)]));
  // Resolve links against the local catalog only. Names never form script paths.
  const params = new URLSearchParams(location.search);
  if (params.has("run") || params.has("point")) {
    const matches = entries.filter(e => e.name === params.get("run"));
    if (matches.length === 1) {
      by("farm").value = matches[0].farm;
      openingLink = {id: entries.indexOf(matches[0]), point: params.get("point")};
    } else {
      openingLink = {warning: "链接中的记录不存在或同名，已显示默认记录。"};
    }
  }
  changeFarm(openingLink?.id);
}
function changeFarm(preferred) {
  options("run", catalog.flatMap((r,i) => r.farm !== by("farm").value ? [] :
    [[i, [r.batch, r.name, r.backend?.toUpperCase()].filter(Boolean).join(" · ")]]));
  if (Number.isInteger(preferred)) by("run").value = preferred;
  changeRun();
}
function changeRun() {
  revision++;
  runID = nav("run");
  record = null;
  by("notice").hidden = false;
  by("notice").textContent = "正在读取本地记录…";
  by("report").hidden = true;
  chunks.clear();
  file(`run-${runID}/data.js`).catch(notice);
}
function reviewCase(id, data) {
  if (id !== runID) return;
  if (data.unavailable) {
    openingLink = null;
    by("round").hidden = true;
    by("notice").textContent = [data.name,data.outcome,data.unavailable].filter(Boolean).join(" · ");
    return;
  }
  record = data;
  options("round", data.rounds.map((r,i) => [i, `第 ${i+1} 轮 · ${r.terminal || "无终态"}`]));
  by("round").hidden = data.rounds.length === 1;
  cameraIDs = Object.keys(data.camera);
  const rank = key => ["gimbal_left","down","gimbal_right"].indexOf(key);
  cameraIDs.sort((a,b) => (rank(a) < 0 ? 3 : rank(a)) - (rank(b) < 0 ? 3 : rank(b)));
  options("lens", cameraIDs.map(k => [k,k]), "全部相机");
  changeRound();
}
function changeRound() {
  revision++;
  selected = null;
  sortie = record.rounds[nav("round")];
  const request = openingLink;
  openingLink = null;
  let warning = request?.warning;
  if (request?.id === runID && request.point != null) {
    selected = sortie.points.find(p => String(p.index) === request.point);
    if (!selected) warning = "链接中的航点不在本轮冻结计划中，已显示默认位置。";
  }
  const [first,stop] = sortie.frame_range;
  trace = record.trace.filter(p => inRound(p[0]));
  by("notice").hidden = true;
  by("report").hidden = false;
  const title = record.planned.aisles ? record.planned.aisles+" 廊巡检" : record.layout || record.name;
  by("title").textContent = [farmName(record.farm), title].filter(Boolean).join(" · ");
  by("subtitle").textContent = [record.backend?.toUpperCase(), record.legacy ? "旧双路" : "机型 " + record.aircraft,
    record.layout, record.layout_revision && "r" + record.layout_revision, "种子 " + record.seed,
    !record.legacy && record.rig_retention && "原片策略 " + record.rig_retention].filter(Boolean).join("   /   ");
  const c = sortie.coverage, g = sortie.clearance;
  const kpi = (label, value, unit="", kind="") => `<div><small>${label}</small><b class="${kind}">${esc(value)}<i>${esc(unit)}</i></b></div>`;
  const count = key => `${graded ? c[key].filter(x => x.complete).length : "—"} / ${record.planned[key]}`;
  const graded = typeof c.passed === "boolean";
  const points = record.legacy ? sortie.photos :
    sortie.points.filter(p => graded ? p.valid === true : p.id && !p.receipt_errors.length).length;
  const landed = record.landed === false ? false : sortie.landed;
  by("kpi").innerHTML =
    kpi("业务终态", sortie.terminal, landed === true ? "已落地" : "未确认落地",
        sortie.terminal === "08" && landed ? "good" : "bad") +
    (record.legacy ? kpi("录像帧数",sortie.products.gimbal?.received) : kpi("全长通过",count("aisles"),"廊")) +
    kpi(record.legacy ? "照片回执" : graded ? "有效检查点" : "已归档检查点",`${points ?? "—"} / ${sortie.points.length}`) +
    (record.legacy ? kpi("校准作业",record.jobs.length) : kpi("有效换廊",count("transitions"))) +
    kpi("五球最小净空", g.clearance_m == null ? "—" : num(1000*g.clearance_m,3),"mm",g.collision?"bad":"") +
    kpi("实时倍率",num(record.timing.ratio,5),"×");
  const messages = unique([warning, ...record.warnings, record.error, sortie.error, ...record.capture_issues, ...sortie.receipt_issues,
    sortie.gates.recording === false ? "录像核账异常，请查看采集与交付。" : null,
    sortie.gates.receipts === false ? "检查点核验异常，请查看抓拍清单。" : null,
    sortie.gates.line === false ? "巡线存在有控制机会却零采用的检查区间，详见检查范围。" : null,
    sortie.gates.line === null && c.line_audit?.sections?.length !== 0 ? "巡线区间证据不足，采用情况待核。" : null,
    g.collision ? `包络侵入 · ${g.box} / ${g.part} · ${num(g.t,3)} s。单独核对桨尖与几何证据。` : null,
    g.plant_travel?.contacts?.length ? `植株全行程预警 ${g.plant_travel.contacts.length} 条，详见校准与净空。` : null,
    g.airframe_04?.separated === false ? "04 整机保守下界未能确认分离，原判定保留。" : null,
    c.passed === false ? "覆盖未达标，请查看检查范围。" : null,
    record.failures.length ? `发现 ${record.failures.length} 个曝光异常，请查看异常列表。` : null]).filter(Boolean);
  by("warnings").innerHTML = messages.length ? `<p>${messages.map(esc).join("　·　")}</p>` : "";
  by("sync").className = "tag " + (record.legacy ? "warn" : "good");
  by("sync").textContent = record.legacy ? "独立时钟" : "按曝光纳秒对齐";
  const scope = record.rig_retention === "checkpoints" ? "日常巡检在录像时段只留各路检查点原片。" :
    record.events_only ? "视觉复现保留逐帧下视原片，其他录像通道只留抓拍原片。" : "全量档保留全部订阅原片。";
  by("basis").textContent = record.legacy ? "旧双路独立曝光，邻近帧仅供观察，显示时间差。点击照片查看原片。" :
    scope + (record.events_only ? "正式全量原片验收需选 full。" : "") +
    "点击“科研原片”查看 JPEG。录像按逐帧索引的 PTS 预览。";
  const p = sortie.points;
  options("lane", unique(p.map(point => point.aisle_id)).map(k => [k,k]),"全部走廊");
  options("level", unique(p.map(point => point.level)).sort((a,b)=>a-b).map(k => [k,`第 ${k} 层`]),"全部层位");
  options("face", unique(p.flatMap(point => Object.values(point.faces))).map(k => [k,faceName(k)]),"全部架面");
  document.querySelector(".filters").hidden = record.legacy;
  by("map").innerHTML = record.maps[nav("round")];
  by("svg").href = `run-${runID}/coverage-${nav("round")+1}.svg`;
  by("routeNote").textContent = "轨迹按真值抽取显示。点击平面位置或高度曲线定位，数值统计保留原始采样。";
  by("film").style.setProperty("--columns",Math.min(3,Math.max(1,cameraIDs.length)));
  by("film").innerHTML = cameraIDs.map(key => `<figure>
    <div class="pixels"><p>读取中…</p><img hidden alt="${esc(key)} 原片"><video hidden muted playsinline></video></div>
    <figcaption><strong>${esc(lensName(key))}<small>${esc(key)}</small></strong><span></span></figcaption>
    <div class="file-status" hidden></div></figure>`).join("");
  position = first;
  by("slider").min = first;
  by("slider").max = Math.max(first,stop - 1);
  by("slider").disabled = by("back").disabled = by("next").disabled = first >= stop;
  renderSections();
  tab = "points";
  filterPoints();
}
function inRound(t) {
  return record.rounds.length === 1 || (t >= (sortie.start_t ?? -Infinity) && t <= (sortie.end_t ?? Infinity));
}
function filtered(point) {
  const face = by("face").value, lens = by("lens").value;
  return (!by("lane").value || point.aisle_id === by("lane").value) &&
    (!by("level").value || String(point.level) === by("level").value) &&
    (!face || (point.faces[lens] ? point.faces[lens] === face : Object.values(point.faces).includes(face)));
}
function filterPoints(keepMoment = false) {
  const accepted = sortie.points.filter(filtered);
  const noMatch = sortie.points.length > 0 && !accepted.length;
  options("point",accepted.map(p => [p.index, `${String(p.index).padStart(2,"0")} · ${p.photo_no}`]),
    noMatch ? "无匹配检查点" : "选择检查点");
  const lens = by("lens").value;
  [...by("film").children].forEach((f,i) => f.classList.toggle("focused",cameraIDs[i] === lens));
  if (!keepMoment) tab = "points";
  // Lens changes affect the list and focus only. A filtered-out stop can still
  // be the displayed exposure, including while a frame block is loading.
  if (keepMoment || noMatch) {
    if (selected && !accepted.includes(selected)) {
      by("point").insertAdjacentHTML("beforeend",
        `<option disabled data-current value="${+selected.index}">${esc(selected.photo_no)} · 筛选外</option>`);
    }
    by("point").value = selected?.index ?? "";
    renderEvents();
    return;
  }
  const pick = accepted.find(p => p.index === selected?.index) || accepted.find(p => p.t != null) || accepted[0];
  if (pick) selectPoint(pick.index);
  else {
    selected = null;
    renderEvents();
    seek(0);
  }
}
function selectPoint(index) {
  selected = sortie.points.find(p => p.index === index);
  by("point").querySelector("[data-current]")?.remove();
  by("point").value = selected?.index ?? "";
  renderEvents();
  if (selected?.group != null) seek(selected.group);
  else if (selected?.t != null) atTime(selected.t);
  else showMissing("当前检查点没有可关联的原片");
}
function issues() {
  const g = sortie.clearance;
  const problems = [];
  if (g.collision) problems.push({title:"最小净空 · " + g.box,detail:`${num(g.clearance_m*1000,3)} mm · ${g.part}`,t:g.t});
  for (const v of g.plant_travel?.contacts || [])
    problems.push({title:"植株 · " + v.box,detail:`${num(v.clearance_m*1000,3)} mm · ${v.part} · ${time(v.t)}`,
      t:v.t,badge:"预警",tone:"warn"});
  const a = g.airframe_04;
  if (a?.separated === false) problems.push({title:"04 整机 · " + a.box,
    detail:`保守下界 ${num(a.lower_bound_m*1000,3)} mm`,t:a.interval_s?.[0],badge:"预警",tone:"warn"});
  for (const p of sortie.points.filter(p => p.valid === false))
    problems.push({title:p.photo_no,detail:p.errors.join(" · ") || "检查点无效",t:p.t});
  for (const error of sortie.coverage.errors || []) problems.push({title:"覆盖",detail:error});
  for (const {section, legs} of lineSections(sortie.coverage.line_audit)) {
    if (section.status === "adopted") continue;
    const zero = section.status === "zero_adoption";
    problems.push({title:`巡线 · ${section.aisle_id} · 第 ${section.level} 层`,
      detail:"航段 " + section.segments.join("、") + (zero ? " · 有控制机会" : " · 证据不足"),
      t:legs.find(s=>Number.isFinite(s?.start_t))?.start_t, badge:zero ? "零采用" : "待核",tone:zero ? "bad" : "warn"});
  }
  for (const gap of sortie.coverage.trajectory_gaps || [])
    problems.push({title:"真值中断",detail:`${time(gap.start_t)} – ${time(gap.end_t)} · ${num(gap.distance_m,3)} m`,t:gap.start_t});
  for (const error of sortie.receipt_issues) problems.push({title:"事件回执",detail:error});
  for (const error of record.capture_issues) problems.push({title:"采集",detail:error});
  for (const [name, product] of Object.entries(sortie.products))
    for (const error of product.issues || [])
      problems.push({title:name+" · 录像",detail:error,t:product.first_bad});
  for (const f of record.failures) {
    if (!inRound(f.t)) continue;
    if (by("lens").value && f.camera_id !== by("lens").value) continue;
    problems.push({title:`${f.camera_id} · #${f.seq}`,detail:f.reason,t:f.t,group:f.group});
  }
  return problems;
}
function renderEvents(limit=80) {
  const turns = sortie.coverage.transitions || [];
  const lists = {
    points:sortie.points.filter(filtered).map(p => ({
      index:p.index, title:record.legacy ? `检查点 ${p.index} · ${num(p.z)} m` : p.photo_no,
      detail: p.t == null ? "无曝光证据" : `${time(p.t)}  ·  ${num(p.x)} m 东`,
      badge:p.valid === true ? "有效" : p.valid === false ? "异常" : "已归档",
      tone:p.valid === true ? "good" : p.valid === false ? "bad" : "",
    })),
    turns:turns.map(x => ({
      title:`${x.from_aisle} → ${x.to_aisle}`, t:x.start_t,
      detail:`${num(x.start_t)} – ${num(x.end_t)} s · 重获 ${num(x.recovered_t)} s`,
      badge:x.complete == null ? "待评分" : x.complete ? "有效" : "未完成",tone:x.complete?"good":"warn",
    })),
    issues:issues()
  };
  const names = {points:"检查点",turns:"换廊",issues:"异常"};
  document.querySelectorAll("[data-tab]").forEach(b => {
    b.classList.toggle("active", b.dataset.tab === tab);
    b.textContent = names[b.dataset.tab] + " " + lists[b.dataset.tab].length;
  });
  const rows = lists[tab];
  let placeholder = "没有符合条件的记录";
  if (tab === "points") placeholder = sortie.points.length ?
    "当前相机和范围没有匹配的检查点，保留原定位。" : "本轮没有检查点记录。";
  if (tab === "issues" && by("lens").value) placeholder = "所选相机没有匹配的异常记录。";
  by("list").innerHTML = rows.slice(0,limit).map((row,i) => {
    const active = row.index != null && row.index === selected?.index;
    const seekTo = row.index != null ? `data-point="${+row.index}"` : row.group != null ?
      `data-group="${+row.group}"` : row.t != null ? `data-time="${+row.t}"` : "disabled";
    return `<button class="${active ? "active" : ""}" ${seekTo}><span>${String(i+1).padStart(2,"0")}</span>
      <span><b>${esc(row.title)}</b><small>${esc(row.detail)}</small></span>${tag(row.badge || "异常",row.tone ?? "bad")}</button>`;
  }).join("") || empty(placeholder);
  if (rows.length > limit) by("list").innerHTML += `<button data-more="${limit + 80}">继续查看</button>`;
  const current = by("list").querySelector(".active");
  if (current) by("list").scrollTop = Math.max(0,current.offsetTop - by("list").offsetTop - by("list").clientHeight/2);
}

function closest(rows, t) {
  let a=0, b=rows.length;
  while (a < b) {
    const m = (a + b) >> 1;
    if (rows[m][0] < t) a = m+1;
    else b = m;
  }
  return a && (a === rows.length || t-rows[a-1][0] < rows[a][0]-t) ? a-1 : a;
}
function showMissing(reason) {
  revision++;
  by("moment").textContent = reason;
  by("location").textContent = "";
  by("visibility").hidden = true;
  by("time").textContent = "—";
  by("number").textContent = "—";
  by("map").querySelector("#cursor")?.remove();
  for (const f of by("film").children) {
    f.querySelector("img").hidden = f.querySelector("video").hidden = true;
    f.querySelector("p").hidden = false;
    f.querySelector("p").textContent = reason;
    f.querySelector("figcaption span").textContent = "—";
    f.querySelector(".file-status").hidden = true;
  }
}
function drawVisibility(group) {
  const cells = new Map(sortie.coverage.cells.map(c=>[c.cell_id,c]));
  const labels = [];
  for (const key of cameraIDs) {
    for (const [id,a,b] of group[key]?.segments || []) {
      const c = cells.get(id);
      if (!c) continue;
      labels.push(`<span><b>${esc(lensName(key))}</b>　${esc(c.aisle_id)} · ${esc(faceName(c.face))} · 第 ${esc(c.level)} 层　X ${num(a,3)} – ${num(b,3)} m</span>`);
    }
  }
  by("visibility").hidden = !labels.length;
  by("visibility").innerHTML = '<strong>廊内可见区间</strong>' + labels.join("");
}
function moveCursor(t,origin) {
  const svg = by("map").querySelector("svg");
  svg.querySelector("#cursor")?.remove();
  const tr = trace, g = sortie.transform;
  if (!tr.length || (!origin && (t < tr[0][0] || t > tr.at(-1)[0]))) {
    by("location").textContent = "无对应真值";
    return;
  }
  const point = origin ? [t,...origin] : tr[closest(tr,t)];
  const x = g.x + g.scale*point[1], y = g.y - g.scale*point[2];
  const tx = g.left + (g.right-g.left)*(t-tr[0][0]) / (tr.at(-1)[0]-tr[0][0] || 1);
  const mark = selected?.x != null ? `<circle cx="${g.x+g.scale*selected.x}" cy="${g.y-g.scale*selected.y}"
                  r="12" stroke="#243f47" stroke-width="1.8" fill="none" stroke-dasharray="3 3"/>` : "";
  svg.insertAdjacentHTML("beforeend",`<g id="cursor" pointer-events="none">
    ${mark}<circle cx="${x}" cy="${y}" r="7" stroke="white" fill="#0b463d" stroke-width="2"/>
    <path d="M${tx} ${g.axis+26} v62" stroke="#133e35" stroke-width="2"/></g>`);
  by("location").textContent = `${origin?"同帧真值":"邻近图示"} ENU  ${point.slice(1).map(v=>num(v,3)).join(" / ")} m · t = ${num(point[0],3)} s`;
}
function cameraView(key, row, i, token) {
  const panel = by("film").children[i];
  const img = panel.querySelector("img"), video = panel.querySelector("video");
  const message = panel.querySelector("p"), label = panel.querySelector("figcaption span");
  const archived = panel.querySelector(".file-status");
  archived.hidden = !row?.archive;
  if (row?.archive) {
    archived.innerHTML = `<b>原片已离线归档 · 序号 ${esc(row.seq)}</b>
      <code>${esc(row.archive)}</code><code>恢复至 ${esc(row.restore_path)}</code>`;
    archived.title = "原片登记的 SHA-256 · " + row.sha256;
  }
  message.hidden = false;
  img.hidden = video.hidden = true;
  img.onclick = img.onkeydown = null;
  img.tabIndex = -1;
  panel.title = "";
  if (!row || row.error) {
    message.textContent = row?.error || "此刻无曝光记录";
    label.textContent = row ? `#${row.seq} · 不可用` : "—";
    return;
  }
  message.textContent = "读取中…";
  const face = selected?.faces[key];
  const sign = selected?.targets?.[key];
  const details = [face ? faceName(face)+" "+(sign ?? "") : "", `#${row.seq}`, `${num(row.latency,1)} ms`];
  if (record.legacy) details.push(`Δ ${num(row.delta,2)} ms`);
  label.textContent = details.filter(Boolean).join("  ·  ");
  panel.title = `${key} · 序号 ${row.seq} · 源帧 ${row.frame}` + (row.source_s == null ? "" : ` · 源时刻 ${num(row.source_s,6)} s`);
  if (row.path) {
    label.textContent = "科研原片 · " + label.textContent;
    img.onload = () => {
      if (revision !== token) return;
      message.hidden = true;
      img.hidden = false;
    };
    img.onerror = () => { if (revision === token) message.textContent = "原片读取失败，请检查文件位置"; };
    img.src = row.path;
    img.tabIndex = 0;
    img.onclick = () => {
      if (revision !== token || img.hidden) return;
      by("detail").textContent = `${panel.title} · ${img.naturalWidth} × ${img.naturalHeight}`;
      by("full").href = row.path;
      by("detailImage").classList.remove("native");
      by("detailImage").src = row.path;
      by("zoom").showModal();
    };
    img.onkeydown = e => { if (e.key === "Enter") img.click(); };
  } else if (row.video && row.pts != null) {
    const seekFrame = () => {
      if (revision !== token) return;
      const start = row.pts / 1000;
      if (Number.isFinite(video.duration) && start >= video.duration) {
        message.textContent = "录像长度不足，无法定位该曝光";
        return;
      }
      // Integer millisecond PTS may round down from a fractional container tick.
      // Seek inside that millisecond so the preceding frame cannot be displayed.
      const offset = Number.isFinite(video.duration) ? Math.min(.0005,(video.duration-start)/2) : .0005;
      video.currentTime = start + offset;
    };
    const show = () => {
      if (revision !== token || video.seeking) return;
      message.hidden = true;
      video.hidden = false;
    };
    video.onseeked = show;
    video.onerror = () => { if (revision === token) message.textContent = "无法预览录像，请用本地播放器打开"; };
    video.onloadedmetadata = seekFrame;
    if (video.getAttribute("src") !== row.video) video.src = row.video;
    else if (video.readyState >= 1) seekFrame();
    label.textContent = `录像 · PTS ${row.pts} ms · #${row.seq}` + (record.legacy ? ` · Δ ${num(row.delta,2)} ms` : "");
  } else {
    message.textContent = row.archive ? "此刻原片已离线，未找到可核对的录像帧" : "缺少图像文件";
  }
}
async function seek(n, t = null) {
  const [first,stop] = sortie.frame_range;
  if (!record || first >= stop) return showMissing("本轮没有曝光记录");
  const frames = record.frames;
  const clamp = v => Math.min(Math.max(first,v),stop - 1);
  n = clamp(n);
  const k = Math.floor(n / frames.size);
  if (!chunks.has(k)) showMissing("正在读取本地索引…");
  const token = ++revision;
  try {
    let rows = await block(k);
    if (revision !== token) return;
    if (t != null) {
      n = clamp(k*frames.size + closest(rows,t));
      const next = (k+1)*frames.size;
      if (next < stop && Math.abs(frames.times[k+1]-t) < Math.abs(rows[n%frames.size][0]-t)) {
        n = next;
        rows = await block(k+1);
        if (revision !== token) return;
      }
    }
    const [stamp, ns, group, origin] = rows[n % frames.size];
    position = n;
    by("slider").value = n;
    by("back").disabled = n === first;
    by("next").disabled = n === stop - 1;
    by("number").textContent = `${n-first+1} / ${stop-first}`;
    by("time").textContent = time(stamp);
    const moment = ns != null ? `${ns.toLocaleString("en-US")} ns` : "时间轴 " + num(stamp,3) + " s";
    by("moment").textContent = moment + (selected ? "  /  " + selected.photo_no : "");
    moveCursor(stamp, origin);
    drawVisibility(group);
    cameraIDs.forEach((key,i) => cameraView(key, group[key],i,token));
  } catch (error) {
    if (revision === token) {
      showMissing("索引不可用");
      notice(error);
    }
  }
}
function atTime(t) {
  const times = record.frames.times;
  const index = Math.max(0,times.findLastIndex(x => x <= t));
  seek(index*record.frames.size,t);
}
function freeSeek() {
  selected = null;
  by("point").querySelector("[data-current]")?.remove();
  by("point").value = "";
  by("list").querySelector(".active")?.classList.remove("active");
}
function selectTime(t) {
  if (!inRound(t)) {
    const index = record.rounds.findIndex(s => t >= s.start_t && t <= s.end_t);
    if (index < 0) {
      showMissing("该时刻在飞行轮次之外，没有对应画面");
      by("viewer").scrollIntoView();
      return;
    }
    by("round").value = index;
    changeRound();
  }
  freeSeek();
  atTime(t);
  if (by("viewer").getBoundingClientRect().bottom < 120) by("viewer").scrollIntoView();
}
function table(headers, rows, css="") {
  if (!rows.length) return empty("无对应记录");
  return `<div class="scroll"><table class="${css}"><thead><tr>${headers.map(v=>`<th>${esc(v)}</th>`).join("")}</tr></thead>
    <tbody>${rows.map(row=>`<tr>${row.map(v=>`<td>${v}</td>`).join("")}</tr>`).join("")}</tbody></table></div>`;
}
function ranges(rows) {
  return rows?.map(([a,b]) => `${num(a,3)}–${num(b,3)} m`).join("、") || "—";
}
function witnessLinks(cell) {
  const list = Object.entries(cell.by_camera || {});
  return list.map(([key,n])=>{
    const item = cell.witnesses?.[key], label = esc(key+" × "+n);
    if (!item) return label;
    return `<button data-witness="${sortie.coverage.cells.indexOf(cell)}" data-camera="${esc(key)}" class="jump" title="定位至本路最长可见区间 · #${esc(item.seq)}">${label}</button>`;
  }).join(" ") || "—";
}
function selectCell(cell, camera) {
  by("lane").value = cell.aisle_id;
  by("level").value = cell.level;
  by("face").value = cell.face;
  const best = camera ? [camera,cell.witnesses[camera]] :
    Object.entries(cell.witnesses || {}).sort((a,b)=>b[1].length_m-a[1].length_m)[0];
  by("lens").value = best ? best[0] : "";
  if (best) {
    freeSeek();
    tab = "points";
    filterPoints(true);
    seek(best[1].group);
  } else filterPoints();
  by("viewer").scrollIntoView();
}
function lineSections(audit) {
  if (!Array.isArray(audit?.sections)) return [];
  const index = new Map((audit.segments || []).map(s=>[s.segment,s]));
  return audit.sections.map(section=>({section,legs:section.segments.map(id=>index.get(id))}));
}
function lineReport(audit) {
  const title = "<h3>巡线采用 · 架面检查区间</h3>";
  if (!Array.isArray(audit?.sections)) return title + empty("区间证据缺失，采用情况待核。");
  const state = s => s.status === "adopted" ? tag("已采用","good") :
    s.status === "zero_adoption" ? tag("零采用","bad") : tag("证据不足","warn");
  const counts = ["inputs","valid","matched_valid","opportunities","adopted"];
  const labels = ["原始输入","有效","匹配有效","控制机会","实际采用"];
  const rows = lineSections(audit).map(({section,legs})=>{
    // A missing command window makes its section total unknown, never zero.
    const totals = counts.map(k => legs.length && legs.every(s=>Number.isFinite(s?.[k])) ?
      legs.reduce((n,s)=>n+s[k],0) : "—");
    return [esc(section.aisle_id),esc(section.level),state(section),...totals,
      esc(section.segments.join("、")),jump(legs[0]?.start_t),jump(legs.at(-1)?.end_t)];
  });
  const summary = rows.length ?
    table(["走廊","层","区间判定",...labels,"航段","开始","结束"],rows) :
    empty("本轮没有需要巡线的连续检查点区间。单个检查点和短距离进出不设区间采用要求。");
  const details = (audit.segments || []).map(s=>[
    esc(s.segment),esc(s.aisle_id),esc(s.level),s.core ? "检查" : "进出或返程",state(s),
    ...counts.map(k=>esc(s[k])),esc(s.observed),esc(s.unverified_decisions),jump(s.start_t),jump(s.end_t)]);
  return title + summary +
    '<p class="note">同廊同层、同向连续检查点之间按整个区间判断是否采用。进出及返程另列。' +
    '有效指已发送且有几何结果。控制机会要求曝光匹配，同一任务、航段、会话与修订下有后续决策。' +
    '其中带几何结果的计为匹配有效，实际采用还需核实控制回执。航段计数不全时合计显示为 —。</p>' +
    (details.length ? "<details><summary>巡线逐段明细</summary>" +
      table(["航段","走廊","层","范围","航段状态",...labels,"控制观测","未核实观测","开始","结束"],details) +
      "</details>" : "");
}
function coverageTable() {
  const c = sortie.coverage, cells = c.cells || [];
  const names = {business:"08 与落地", clearance:"五球净空", coverage:"覆盖",
                 receipts:"抓拍核账", recording:"录像核账", capture:"采集核账", line:"巡线采用"};
  by("gates").innerHTML = Object.entries(sortie.gates).map(([k,ok]) => {
    if (k === "line" && ok === false) return tag("巡线 · 有零采用区间","bad");
    if (k === "line" && ok == null && c.line_audit?.sections?.length === 0) return tag("巡线 · 无适用区间","");
    return tag(names[k] + (ok == null ? " · 待核" : ok ? " ✓" : " · 异常"),ok == null ? "" : ok ? "good" : "bad");
  }).join("");
  by("lineAudit").innerHTML = "line_audit" in c ? lineReport(c.line_audit) : "";
  for (const id of ["passes","cellDetails"])
    by(id).parentElement.hidden = !cells.length;
  by("transfers").innerHTML = c.transitions?.length ? '<h3>换廊与恢复</h3>' +
    table(["起止廊","出口","出界","入界","重获实测线","恢复用时 s","首次有效抓拍","最小净空 mm","最窄时刻","核验"],
      c.transitions.map(t=>[esc(t.from_aisle+" → "+t.to_aisle),t.end==="west"?"西":"东",
        jump(t.start_t),jump(t.end_t),jump(t.recovered_t),num(t.recovery_s,3),jump(t.inspection_t),
        num(t.clearance?.clearance_m*1000,3),jump(t.clearance?.t),esc(t.errors?.join(" · ")|| (t.complete?"有效":"待核"))])) : "";
  if (!cells.length) {
    by("total").textContent = "";
    by("cover").innerHTML = empty(record.legacy ?
      "旧计划仅按检查点核账，没有多廊架面覆盖结论。" : "没有独立的架面评分。请先生成该记录的 coverage.json。");
    by("gaps").innerHTML = "";
    return;
  }
  const completed = c.passed == null ? "—" : cells.filter(x=>x.complete).length;
  by("total").textContent = `完整单元 ${completed} / ${cells.length}  ·  中心线 ${num(c.covered_length_m)} / ${num(c.planned_length_m)} m  ·  总航程 ${num(c.distance_m)} m`;
  const levels = unique(cells.map(cell => cell.level)).sort((a,b) => a-b);
  const ids = unique(cells.map(cell => cell.aisle_id));
  const heat = [];
  for (const id of ids) for (const face of ["north","south"]) {
    const side = cells.filter(x => x.aisle_id === id && x.face === face);
    if (!side.length) continue;
    heat.push([esc(id),esc(side[0].rack_id),faceName(face), ...levels.map(level => {
      const cell = side.find(x => x.level === level);
      if (!cell) return "—";
      if (cell.complete == null) return `<button data-cell="${cells.indexOf(cell)}">待评分</button>`;
      const length = cell.end_x_m - cell.start_x_m;
      const gaps = (cell.gaps || []).map(([x,y]) => `<i style="left:${100*(x-cell.start_x_m)/length}%;width:${100*(y-x)/length}%"></i>`).join("");
      const title = (cell.complete ? "完整" : "缺口 " + ranges(cell.gaps)) + " · 有效曝光 " + cell.frames;
      return `<button data-cell="${cells.indexOf(cell)}" class="${cell.complete ? "good" : "bad"}" title="${esc(title)}">
        ${cell.complete ? "完整" : "待核对"}${gaps}</button>`;
    })]);
  }
  by("cover").innerHTML = table(["走廊","架排","架面",...levels.map(l=>"第 "+l+" 层")],heat,"heat");
  by("passes").innerHTML = table(["走廊","贯穿方向","进入","离开","全廊采用实测线","重获","最大横向偏差 m","累计覆盖长度 m"],
    c.aisles.flatMap(lane=>(lane.passes?.length ? lane.passes : [{}]).map(p=>[
      esc(lane.aisle_id),p.direction===1?"向东":p.direction===-1?"向西":"—",
      jump(p.start_t),jump(p.end_t),esc(p.line_observed),jump(p.recovered_t),
      num(p.max_cross_track_m,3),num(lane.covered_length_m,3)])));
  by("cellDetails").innerHTML = table(["单元","有效曝光","各路命中","首帧","末帧","已覆盖 X","缺口 X"], cells.map(cell=>
    [esc(cell.cell_id),esc(cell.frames),witnessLinks(cell),
      jump(cell.first_t),jump(cell.last_t),esc(ranges(cell.segments)),esc(ranges(cell.gaps))]));
  const gaps = [...(c.aisles || []), ...cells].filter(r=>r.complete === false);
  by("gaps").innerHTML = '<p class="tiny">点击单元查看廊内单帧可见区间最长的画面，缺少逐帧证据时定位计划检查点。红线和缺口按东向 X 坐标标出。展开下方架面明细可分相机复核。</p>' +
    (gaps.length ? table(["未完成范围","缺口 X","有效曝光"],gaps.map(cell =>
      [esc(cell.cell_id || cell.aisle_id),esc(ranges(cell.gaps)),esc(cell.frames)])) : "");
}
function clearancePanel(g, audit, url) {
  const interval = span => span?.map(jump).join(" – ") || "—";
  const nearest = gaps => {
    if (!gaps) return "—";
    const [name,value] = Object.entries(gaps).sort((a,b)=>a[1]-b[1])[0];
    return `${esc(name)} · ${num(value*1000,3)} mm`;
  };
  let html = g.clearance_m == null ? empty("无净空记录") :
    table(["部件","对象","五球净空 mm","时刻","桨尖见证"],(g.contacts?.length ? g.contacts : [g]).map(v =>
      [esc(v.part),esc(v.box),tag(num(v.clearance_m*1000,3),v.clearance_m <= 0 ? "bad" : "good"),
        jump(v.t),v.tip_witness ? "有" : "未记录"])) +
    '<p class="note">负净空保留原碰撞告警。包络侵入与桨尖实际接触分别判断，未记录见证时请打开原始指标查看网格复核。</p>';
  const h = g.plant_travel, a = g.airframe_04;
  if (h || a) {
    html += table(["保守检查","界限 mm","最近对象","时刻或区间","原判定"],[
      ["叶片全行程与五球净空",num(h?.clearance_m*1000,3),esc(h?.box),jump(h?.t),
       h ? (h.collision ? tag("需几何复核","warn") : "分离") : "—"],
      ["04 整机保守下界",num(a?.lower_bound_m*1000,3),esc(a?.box),interval(a?.interval_s),
       a ? (a.separated ? "分离" : tag("需几何复核","warn")) : "—"]]);
  }
  if (h?.contacts?.length) {
    html += `<h3>植株全行程预警 · ${h.contacts.length} 条</h3>` +
      table(["对象","五球部件","原净空 mm","预警时刻","桨尖见证","该时刻复核 · 最近组件与轴向间隙"],
        h.contacts.map(v=>{
          const event = audit?.reviewed[v.box]?.review.find(r=>r.t===v.t && r.part===v.part);
          return [esc(v.box),esc(v.part),tag(num(v.clearance_m*1000,3),"warn"),jump(v.t),
            v.tip_witness ? "有" : "未记录",nearest(event?.component_min_m)];
        }));
  }
  if (audit) {
    const rows = Object.entries(audit.reviewed).sort((a,b)=>a[1].min_axis_gap_m-b[1].min_axis_gap_m);
    html += `<h3>04 独立几何复核 · 整次记录</h3><div class="row">${audit.all_chords_separated ?
        tag("报告确认全部姿态弦分离","good") : tag("仍有区间未能确认分离","warn")}
        <span>真值姿态弦 ${audit.truth_chords} 条 · 候选对象 ${rows.length} 个</span>${link(url,"原始复核文件")}</div>
      <p class="note">轴向间隙仅适用于各对象的候选区间。预警时刻与最小间隙时段可能不同。非正值表示无法确认分离。复核不改变原告警、覆盖评分或验收判定。</p>`;
    if (rows.length) html += table(["对象","候选弦数","未确认弦数","最近组件与最小轴向间隙","最小间隙区间"],
      rows.map(([box,r])=>[esc(box),r.chords,r.unresolved_chords,nearest(r.component_min_m),interval(r.interval_s)]));
  }
  return html;
}
function renderSections() {
  coverageTable();
  by("ledger").innerHTML = table(["航点","拍摄事件","定位","曝光 ns","相机与原片","标牌","见证像素","SHA-256","核验"],sortie.points.flatMap(p =>
    (Object.keys(p.images).length ? Object.entries(p.images) : [["",{}]]).map(([name,image]) =>
      [esc(p.index),esc(p.id),jump(p.t),esc(p.exposure_ns),name ? link(image.path,name) : esc(p.photo_no),
       esc(p.targets?.[name]),esc(p.details[name]?.witness_px?.join(" / ")),`<code>${esc(image.sha256)}</code>`,
       esc(p.errors.join(" · ") || (p.valid ? "有效" : "—"))])));
  by("measurement").textContent = (record.verify_images ? "对本机留存原片逐帧核对摘要和解码。" :
    "按曝光索引检查原片路径，另核抓拍原片的摘要与解码。") +
    "采集和性能按整段会话统计，录像只列本轮。未订阅时隙不计缺失。源频率取曝光时刻，交付频率取接收时刻。";
  const entries = Object.entries(record.camera), inventory = record.original_archive;
  by("archives").hidden = !inventory;
  if (inventory) {
    const scan = inventory.archive_bytes_verified ?
      "生成本页时已读回所有分卷，逐包、逐张复算摘要。包内原片未在本页做像素解码。" :
      "已核对本机索引与曝光日志，未复算归档包和包内原片的摘要。";
    const detail = inventory.index_valid ?
      `${inventory.offline} 张原片在离线归档中。${scan}影像区按录像 PTS 预览，可按包名、序号及路径恢复原片。` :
      "归档索引未通过核对。所有本机缺片都计入异常。";
    by("archives").innerHTML = '<h3>原片离线归档</h3>' + empty(detail) + (inventory.archives.length ?
      table(["交接包","索引登记","本机离线","包大小 MiB","逐片索引","包 SHA-256（登记值）"],
        inventory.archives.map(a=>[esc(a.name),esc(a.count),esc(a.offline),num(a.bytes/1048576,3),
          link(a.index_link,a.index),`<code>${esc(a.sha256)}</code>`])) : "");
  }
  const originalColumns = inventory ? ["索引可用","本机原片","离线归档"] : ["可用","原片"];
  by("cameras").innerHTML = table(["相机 ID","应收","实收","解码","缺失","未订阅","曝光索引",...originalColumns,"逆序",
    "源 Hz","交付 Hz","队列峰值","最长交付间隔 ms","异常"], entries.map(([name,data])=>{
      const source = record.capture?.cameras?.[name] || {};
      return [esc(name),...["expected","delivered","decoded","missing","unsubscribed"].map(k=>esc(source[k])),
        esc(data.indexed),esc(data.available),esc(data.originals),...(inventory?[esc(data.archived)]:[]),esc(data.out_of_order),
        num(data.source_hz,3),num(data.fps,3),esc(source.peak ?? data.queued?.max),num(data.interval_ms?.max),
        esc(Object.entries(data.errors).map(([k,n])=>`${k} × ${n}`).join(" · ") || "—")];
    }));
  by("videos").innerHTML = table(["相机 ID","核对","应收","实收","写入","解码","缺失","重复","乱序","错路",
    "队列峰值","文件","索引","逐帧核对","异常"], Object.entries(sortie.products).map(([name,data])=>[
      esc(name),data.issues ? (data.issues.length ? tag("异常","bad") : tag("一致","good")) : "—",
      ...["expected","received","written","decoded","missing","duplicates","out_of_order","wrong_route","queue_peak"].map(k=>esc(data[k])),
      link(data.video,"录像"),link(data.frames,"逐帧索引"),esc(data.checked),esc(data.issues?.join(" · ") || "—")]));
  by("videoNote").textContent = record.legacy ? "旧录像使用原回执。无法独立核账的字段留空。" :
    `本轮业务事件 ${sortie.photos ?? "—"} 次。各路照片 ${Object.entries(sortie.photos_by_camera || {}).map(([k,n])=>k+" × "+n).join("、") || "—"}。最大抓拍曝光时差 ${sortie.max_capture_skew_ns ?? "—"} ns。核对录像摘要、逐帧索引和解码回执，解码统计来自归档器。`;
  const timing = record.timing, controls = record.controls;
  by("clock").textContent = `仿真 ${num(timing.source_s)} s  /  墙钟 ${num(timing.wall_s)} s  ·  控制超期 ${controls.deadline_count_last ?? "—"}  ·  诊断跳号 ${controls.sequence_breaks ?? "—"}` +
    (record.legacy ? "  ·  旧云台计至编码完成" : "");
  const measures = [["控制周期 ms",record.periods],["跟踪时钟间隔 ms",controls.tracking_interval_ms],
    ["位姿年龄 ms",controls.pose_age_ms],["控制消息交付 ms",controls.arrival_ms]];
  for (const [name,data] of entries) {
    measures.push([name + " · 延迟 ms",data.latency_ms],[name+" · 交付间隔 ms",data.interval_ms],
      [name+" · 曝光间隔 ms",data.source_ms],[name+" · 排队",data.queued]);
    if (!record.legacy) measures.push([name+" · 源采样偏差 ms",data.sample_delta_ms],
      [name+" · 采样至归档 ms",data.saved_ms]);
  }
  const titles = {cpu_pct:"进程 CPU %",host_cpu_pct:"整机 CPU %",rss_mib:"进程 RSS MiB",gpu_pct:"GPU %",gpu_mib:"显存 MiB",write_mib_s:"进程写入 MiB/s"};
  for (const [name,v] of Object.entries(record.resources)) measures.push([titles[name] || name,v]);
  by("stats").innerHTML = table(["指标","样本","中位","P95","P99","最大","峰值时刻"],
    measures.map(([name,d])=>[esc(name),esc(d?.samples),...["median","p95","p99","max"].map(k=>num(d?.[k],3)),jump(d?.at)]));
  by("calibration").innerHTML = table(["Tag","模式","看到","校准窗口","触发","应用","匹配","融合","相机释放","结果"],
    record.jobs.filter(j=>inRound(j.times?.start)).map(j => [esc(j.tag_id),esc(j.operation),esc(j.seen?.join(" / ")),esc(j.window?.join(" → ")),
      jump(j.times?.start),jump(j.times?.active),esc(j.identity_matched),jump(j.times?.fused),esc(j.camera_released),esc(j.outcome)]));
  by("clearance").innerHTML = clearancePanel(sortie.clearance,record.geometry_audit,record.links["geometry-audit.json"]);
  by("mission").innerHTML = table(["时刻","事件","票据","策略 / 生成 / 跟踪","锁定","解锁","在地","保护动作"],
    sortie.changes.map(row=>[jump(row.t),row.stage==="submitted"?"任务下发":"状态变化",esc(row.ticket),
      esc((row.profile || [row.strategy,row.locked_generator,row.locked_tracker]).join(" / ")),
      esc(row.locked),esc(row.armed),esc(row.on_ground),esc(row.failsafe||"—")]));
  const identities = [["Git",record.git],["航次",record.run_id],["采集会话",record.session_id],
    ["源时钟起点 ns",record.origin_source_ns],["布局",record.layout_hash],["网格版本",record.mesh_version],
    ["厂房几何",record.hall_hash],["厂房 GLB",record.hall_sha256],["器官绑定",record.binding_hash],
    ["UE 网格",record.geometry_sha256],["UE 器官表",record.organ_hash],["计划",record.plan_hash],["装配",record.rig_hash],
    ["03 任务",sortie.command_id],["票据",sortie.ticket],["批次结果",record.outcome],["记录状态",record.status]];
  by("versions").innerHTML = table(["对象","本轮值"],identities.map(([name,value])=>[name,`<code>${esc(value)}</code>`]));
  by("links").innerHTML = [link(`run-${runID}/summary.json`,"本页统计"),
    ...Object.entries({...record.links,...sortie.links}).filter(([,v])=>v).map(([k,v])=>link(v,k))].join("");
}

by("farm").onchange = changeFarm;
by("run").onchange = changeRun;
by("round").onchange = changeRound;
by("point").onchange = () => by("point").value ? selectPoint(nav("point")) : freeSeek();
for (const id of ["lane","face","level"]) by(id).onchange = () => filterPoints();
by("lens").onchange = () => filterPoints(true);
by("clear").onclick = () => {
  for (const id of ["lane","face","level","lens"]) by(id).value = "";
  filterPoints(true);
};
by("slider").oninput = () => { freeSeek(); seek(nav("slider")); };
by("back").onclick = () => { freeSeek(); seek(position-1); };
by("next").onclick = () => { freeSeek(); seek(position+1); };
by("close").onclick = () => by("zoom").close();
by("detailImage").onclick = e => e.target.classList.toggle("native");
by("map").onclick = e => {
  if (e.target.closest("[data-time]") || !trace.length) return;
  const svg = by("map").querySelector("svg");
  const point = new DOMPoint(e.clientX,e.clientY).matrixTransform(svg.getScreenCTM().inverse());
  const tr = trace, g = sortie.transform;
  if (e.target.closest("[data-height]")) {
    const f = (point.x-g.left)/(g.right-g.left);
    return selectTime(tr[0][0] + f*(tr.at(-1)[0]-tr[0][0]));
  }
  let nearest = Infinity, t;
  for (const [s,x,y] of tr) {
    const d = Math.hypot(g.x + x*g.scale - point.x, g.y - y*g.scale - point.y);
    if (d < nearest) { nearest = d; t = s; }
  }
  selectTime(t);
};
document.addEventListener("click",e => {
  const target = e.target.closest("[data-point],[data-time],[data-tab],[data-cell],[data-group],[data-more],[data-witness]");
  if (!target || !record) return;
  const d = target.dataset;
  if (d.tab != null) { tab = d.tab; renderEvents(); }
  if (d.more != null) renderEvents(+d.more);
  if (d.point != null) selectPoint(+d.point);
  if (d.group != null) {
    freeSeek(); seek(+d.group);
    if (by("viewer").getBoundingClientRect().bottom < 120) by("viewer").scrollIntoView();
  }
  else if (d.time != null) selectTime(+d.time);
  if (d.cell != null) selectCell(sortie.coverage.cells[+d.cell]);
  if (d.witness != null) selectCell(sortie.coverage.cells[+d.witness],d.camera);
});
document.addEventListener("keydown",e => {
  if (!record || by("zoom").open || e.target.closest("input,select") || e.altKey || e.metaKey || e.ctrlKey) return;
  if (e.key === "ArrowLeft") by("back").click();
  if (e.key === "ArrowRight") by("next").click();
});
