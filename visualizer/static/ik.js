"use strict";

const bridge = new Bridge();
watchConnection(bridge);

const canvas = document.getElementById("view");
const ctx = canvas.getContext("2d");

const PRESETS = {
  two_link: `<robot name="two_link">
  <link name="base"/><link name="upper"/><link name="fore"/><link name="tip"/>
  <joint name="shoulder" type="revolute"><parent link="base"/><child link="upper"/>
    <axis xyz="0 0 1"/><limit lower="-3.0" upper="3.0"/></joint>
  <joint name="elbow" type="revolute"><parent link="upper"/><child link="fore"/>
    <origin xyz="1 0 0"/><axis xyz="0 0 1"/><limit lower="-2.0" upper="2.0"/></joint>
  <joint name="tip_mount" type="fixed"><parent link="fore"/><child link="tip"/>
    <origin xyz="1 0 0"/></joint>
</robot>`,
  three_link_prism: `<robot name="rev_prism">
  <link name="base"/><link name="l1"/><link name="l2"/><link name="tip"/>
  <joint name="j1" type="revolute"><parent link="base"/><child link="l1"/>
    <axis xyz="0 0 1"/><limit lower="-3.14" upper="3.14"/></joint>
  <joint name="j2" type="prismatic"><parent link="l1"/><child link="l2"/>
    <origin xyz="0.8 0 0"/><axis xyz="1 0 0"/><limit lower="-0.5" upper="1.5"/></joint>
  <joint name="j3" type="revolute"><parent link="l2"/><child link="tip"/>
    <origin xyz="0.4 0 0"/><axis xyz="0 0 1"/><limit lower="-3.14" upper="3.14"/></joint>
</robot>`,
  spatial_3d: `<robot name="spatial_3d">
  <link name="base"/><link name="l1"/><link name="l2"/><link name="tip"/>
  <joint name="yaw" type="continuous"><parent link="base"/><child link="l1"/>
    <origin xyz="0 0 0.4"/><axis xyz="0 0 1"/></joint>
  <joint name="pitch" type="revolute"><parent link="l1"/><child link="l2"/>
    <origin xyz="0 0 0.2"/><axis xyz="0 1 0"/><limit lower="-2.5" upper="2.5"/></joint>
  <joint name="reach" type="revolute"><parent link="l2"/><child link="tip"/>
    <origin xyz="0.9 0 0"/><axis xyz="0 1 0"/><limit lower="-2.5" upper="2.5"/></joint>
</robot>`
};

let model = null;
let jointValues = {};
let animTimer = null;
let camYaw = 0.6;
let camPitch = 0.45;
let dragging = false;
let lastMouse = null;

function parseVec3(str, def) {
  if (!str) return def.slice();
  const parts = str.trim().split(/\s+/).map(Number);
  return parts.length === 3 && parts.every(Number.isFinite) ? parts : def.slice();
}

function matMul(a, b) {
  const out = new Float64Array(16);
  for (let c = 0; c < 4; c++) {
    for (let r = 0; r < 4; r++) {
      out[c * 4 + r] =
        a[0 * 4 + r] * b[c * 4 + 0] +
        a[1 * 4 + r] * b[c * 4 + 1] +
        a[2 * 4 + r] * b[c * 4 + 2] +
        a[3 * 4 + r] * b[c * 4 + 3];
    }
  }
  return out;
}

function matIdentity() {
  const m = new Float64Array(16);
  m[0] = m[5] = m[10] = m[15] = 1;
  return m;
}

function matOrigin(xyz, rpy) {
  const [rr, pp, yy] = rpy;
  const cr = Math.cos(rr), sr = Math.sin(rr);
  const cp = Math.cos(pp), sp = Math.sin(pp);
  const cy = Math.cos(yy), sy = Math.sin(yy);
  const m = matIdentity();
  m[0] = cy * cp;
  m[1] = sy * cp;
  m[2] = -sp;
  m[4] = cy * sp * sr - sy * cr;
  m[5] = sy * sp * sr + cy * cr;
  m[6] = cp * sr;
  m[8] = cy * sp * cr + sy * sr;
  m[9] = sy * sp * cr - cy * sr;
  m[10] = cp * cr;
  m[12] = xyz[0];
  m[13] = xyz[1];
  m[14] = xyz[2];
  return m;
}

function matAxisAngle(axis, angle) {
  const n = Math.hypot(axis[0], axis[1], axis[2]);
  if (n < 1e-12 || Math.abs(angle) < 1e-15) return matIdentity();
  const x = axis[0] / n, y = axis[1] / n, z = axis[2] / n;
  const c = Math.cos(angle), s = Math.sin(angle), t = 1 - c;
  const m = matIdentity();
  m[0] = t * x * x + c;     m[4] = t * x * y - s * z; m[8] = t * x * z + s * y;
  m[1] = t * x * y + s * z; m[5] = t * y * y + c;     m[9] = t * y * z - s * x;
  m[2] = t * x * z - s * y; m[6] = t * y * z + s * x; m[10] = t * z * z + c;
  return m;
}

function rpyToQuat(r, p, y) {
  const cr = Math.cos(r * 0.5), sr = Math.sin(r * 0.5);
  const cp = Math.cos(p * 0.5), sp = Math.sin(p * 0.5);
  const cy = Math.cos(y * 0.5), sy = Math.sin(y * 0.5);
  return {
    w: cr * cp * cy + sr * sp * sy,
    x: sr * cp * cy - cr * sp * sy,
    y: cr * sp * cy + sr * cp * sy,
    z: cr * cp * sy - sr * sp * cy
  };
}

function parseUrdf(text) {
  const doc = new DOMParser().parseFromString(text, "text/xml");
  const robot = doc.querySelector("robot");
  if (!robot) return null;
  const links = [];
  const childSet = new Set();
  for (const el of robot.children) {
    if (el.tagName === "link" && el.getAttribute("name")) {
      links.push(el.getAttribute("name"));
    }
  }
  const joints = [];
  for (const el of robot.children) {
    if (el.tagName !== "joint") continue;
    const name = el.getAttribute("name");
    const type = el.getAttribute("type");
    const p = el.querySelector(":scope > parent")?.getAttribute("link");
    const c = el.querySelector(":scope > child")?.getAttribute("link");
    if (!name || !type || !p || !c) continue;
    childSet.add(c);
    const origin = el.querySelector(":scope > origin");
    const xyz = parseVec3(origin?.getAttribute("xyz"), [0, 0, 0]);
    const rpy = parseVec3(origin?.getAttribute("rpy"), [0, 0, 0]);
    const axis = parseVec3(el.querySelector(":scope > axis")?.getAttribute("xyz"), [1, 0, 0]);
    const lim = el.querySelector(":scope > limit");
    const lower = lim && lim.getAttribute("lower") !== null ? Number(lim.getAttribute("lower")) : -3.14;
    const upper = lim && lim.getAttribute("upper") !== null ? Number(lim.getAttribute("upper")) : 3.14;
    joints.push({ name, type, parent: p, child: c, xyz, rpy, axis, lower, upper });
  }
  const roots = links.filter((l) => !childSet.has(l));
  if (roots.length !== 1) return null;
  return { root: roots[0], links, joints };
}

function computeFk() {
  if (!model) return {};
  const poses = {};
  poses[model.root] = matIdentity();
  const byParent = {};
  for (const j of model.joints) {
    (byParent[j.parent] = byParent[j.parent] || []).push(j);
  }
  const queue = [model.root];
  while (queue.length > 0) {
    const link = queue.shift();
    const parentPose = poses[link];
    for (const j of (byParent[link] || [])) {
      const q = jointValues[j.name] || 0;
      const tOrig = matOrigin(j.xyz, j.rpy);
      let tMot = matIdentity();
      if (j.type === "revolute" || j.type === "continuous") {
        tMot = matAxisAngle(j.axis, q);
      } else if (j.type === "prismatic") {
        tMot[12] = q * j.axis[0];
        tMot[13] = q * j.axis[1];
        tMot[14] = q * j.axis[2];
      }
      poses[j.child] = matMul(parentPose, matMul(tOrig, tMot));
      queue.push(j.child);
    }
  }
  return poses;
}

function populateControls() {
  const eeSel = document.getElementById("eeFrame");
  const prevEe = eeSel.value;
  eeSel.innerHTML = "";
  const jc = document.getElementById("jointControls");
  jc.innerHTML = "";
  if (!model) return;
  for (const l of model.links) {
    const opt = document.createElement("option");
    opt.value = l;
    opt.textContent = l;
    eeSel.appendChild(opt);
  }
  if (model.links.includes(prevEe)) {
    eeSel.value = prevEe;
  } else if (model.links.length > 0) {
    eeSel.value = model.links[model.links.length - 1];
  }
  for (const j of model.joints) {
    if (j.type === "fixed") continue;
    if (!(j.name in jointValues)) jointValues[j.name] = 0;
    const row = document.createElement("label");
    const min = j.type === "continuous" ? -6.28 : j.lower;
    const max = j.type === "continuous" ? 6.28 : j.upper;
    row.innerHTML = `${j.name} (${j.type}): <span id="val_${j.name}">${jointValues[j.name].toFixed(3)}</span>
      <input type="range" min="${min}" max="${max}" step="0.01" value="${jointValues[j.name]}" data-joint="${j.name}">`;
    row.querySelector("input").oninput = (e) => {
      jointValues[j.name] = Number(e.target.value);
      document.getElementById(`val_${j.name}`).textContent = jointValues[j.name].toFixed(3);
      draw();
    };
    jc.appendChild(row);
  }
}

function syncSliders() {
  for (const input of document.querySelectorAll("#jointControls input[data-joint]")) {
    const name = input.getAttribute("data-joint");
    const v = jointValues[name] || 0;
    input.value = String(v);
    const span = document.getElementById(`val_${name}`);
    if (span) span.textContent = v.toFixed(3);
  }
}

function projectPoint(p) {
  const mode = document.getElementById("viewMode").value;
  const scale = 110;
  const cx = canvas.width * 0.5;
  const cy = canvas.height * 0.55;
  if (mode === "xy") {
    return [cx + p[0] * scale, cy - p[1] * scale];
  }
  if (mode === "xz") {
    return [cx + p[0] * scale, cy - p[2] * scale];
  }
  const cyaw = Math.cos(camYaw), syaw = Math.sin(camYaw);
  const cpitch = Math.cos(camPitch), spitch = Math.sin(camPitch);
  const rx = cyaw * p[0] - syaw * p[1];
  const ry = syaw * p[0] + cyaw * p[1];
  const rz = p[2];
  const screenX = cx + rx * scale;
  const screenY = cy - (rz * cpitch - ry * spitch) * scale;
  return [screenX, screenY];
}

function unprojectClick(sx, sy) {
  const mode = document.getElementById("viewMode").value;
  const scale = 110;
  const cx = canvas.width * 0.5;
  const cy = canvas.height * 0.55;
  if (mode === "xy") {
    return [(sx - cx) / scale, (cy - sy) / scale, null];
  }
  if (mode === "xz") {
    return [(sx - cx) / scale, null, (cy - sy) / scale];
  }
  return null;
}

function draw() {
  ctx.clearRect(0, 0, canvas.width, canvas.height);

  // Grid
  ctx.strokeStyle = "#eee";
  ctx.lineWidth = 1;
  for (let g = -3; g <= 3; g += 0.5) {
    const a = projectPoint([g, -3, 0]);
    const b = projectPoint([g, 3, 0]);
    ctx.beginPath(); ctx.moveTo(a[0], a[1]); ctx.lineTo(b[0], b[1]); ctx.stroke();
    const c = projectPoint([-3, g, 0]);
    const d = projectPoint([3, g, 0]);
    ctx.beginPath(); ctx.moveTo(c[0], c[1]); ctx.lineTo(d[0], d[1]); ctx.stroke();
  }

  // Root axes
  const o = projectPoint([0, 0, 0]);
  const ax = projectPoint([0.3, 0, 0]);
  const ay = projectPoint([0, 0.3, 0]);
  const az = projectPoint([0, 0, 0.3]);
  ctx.lineWidth = 2;
  ctx.strokeStyle = "#d33"; ctx.beginPath(); ctx.moveTo(o[0], o[1]); ctx.lineTo(ax[0], ax[1]); ctx.stroke();
  ctx.strokeStyle = "#2a7"; ctx.beginPath(); ctx.moveTo(o[0], o[1]); ctx.lineTo(ay[0], ay[1]); ctx.stroke();
  ctx.strokeStyle = "#36c"; ctx.beginPath(); ctx.moveTo(o[0], o[1]); ctx.lineTo(az[0], az[1]); ctx.stroke();

  const poses = computeFk();
  if (model) {
    for (const j of model.joints) {
      const mp = poses[j.parent];
      const mc = poses[j.child];
      if (!mp || !mc) continue;
      const p0 = projectPoint([mp[12], mp[13], mp[14]]);
      const p1 = projectPoint([mc[12], mc[13], mc[14]]);
      ctx.strokeStyle = j.type === "fixed" ? "#888" : "#1d1d1b";
      ctx.lineWidth = j.type === "fixed" ? 2 : 4;
      ctx.beginPath();
      ctx.moveTo(p0[0], p0[1]);
      ctx.lineTo(p1[0], p1[1]);
      ctx.stroke();
    }
    for (const l of model.links) {
      const m = poses[l];
      if (!m) continue;
      const pt = projectPoint([m[12], m[13], m[14]]);
      const isEe = l === document.getElementById("eeFrame").value;
      ctx.fillStyle = isEe ? "#0969da" : "#d97706";
      ctx.beginPath();
      ctx.arc(pt[0], pt[1], isEe ? 6 : 4, 0, Math.PI * 2);
      ctx.fill();
      ctx.fillStyle = "#333";
      ctx.font = "11px monospace";
      ctx.fillText(l, pt[0] + 7, pt[1] - 5);
    }
    const ee = poses[document.getElementById("eeFrame").value];
    if (ee) {
      document.getElementById("eeReadout").textContent =
        `EE: (${ee[12].toFixed(3)}, ${ee[13].toFixed(3)}, ${ee[14].toFixed(3)})`;
    }
  }

  // Target marker
  const tx = Number(document.getElementById("tx").value) || 0;
  const ty = Number(document.getElementById("ty").value) || 0;
  const tz = Number(document.getElementById("tz").value) || 0;
  const tp = projectPoint([tx, ty, tz]);
  ctx.strokeStyle = "#b42318";
  ctx.lineWidth = 2;
  ctx.beginPath();
  ctx.moveTo(tp[0] - 8, tp[1]); ctx.lineTo(tp[0] + 8, tp[1]);
  ctx.moveTo(tp[0], tp[1] - 8); ctx.lineTo(tp[0], tp[1] + 8);
  ctx.stroke();
  ctx.beginPath();
  ctx.arc(tp[0], tp[1], 7, 0, Math.PI * 2);
  ctx.stroke();
}

function buildJointState() {
  const names = [];
  const position = [];
  if (model) {
    for (const j of model.joints) {
      if (j.type !== "fixed") {
        names.push(j.name);
        position.push(jointValues[j.name] || 0);
      }
    }
  }
  return { name: names, position };
}

function buildStepArgs() {
  return {
    joint_state: buildJointState(),
    endeffector_frame: document.getElementById("eeFrame").value,
    endeffector_pose: {
      position: {
        x: Number(document.getElementById("tx").value) || 0,
        y: Number(document.getElementById("ty").value) || 0,
        z: Number(document.getElementById("tz").value) || 0
      },
      orientation: rpyToQuat(
        Number(document.getElementById("tr").value) || 0,
        Number(document.getElementById("tp").value) || 0,
        Number(document.getElementById("tyaw").value) || 0
      )
    },
    ik_position_only: document.getElementById("posOnly").checked,
    method: document.getElementById("method").value,
    step_length: Number(document.getElementById("stepLen").value) || 0.1,
    damping: Number(document.getElementById("damping").value) || 0.0
  };
}

function applySolution(sol) {
  if (!sol || !Array.isArray(sol.name) || !Array.isArray(sol.position)) return;
  for (let i = 0; i < sol.name.length; i++) {
    jointValues[sol.name[i]] = Number(sol.position[i]) || 0;
  }
  syncSliders();
  draw();
}

function showReply(obj) {
  const text = JSON.stringify(obj, null, 2);
  document.getElementById("ikOut").textContent =
    text.length > 6000 ? text.slice(0, 6000) + "\n... (truncated)" : text;
}

document.getElementById("example").onclick = async () => {
  const out = document.getElementById("reply");
  out.textContent = "calling...";
  try {
    const reply = await bridge.call("/param_server/get_param", {name: "robot_description"});
    const text = JSON.stringify(reply, null, 2);
    out.textContent = text.length > 4000 ? text.slice(0, 4000) + "\n... (cut at 4000 characters)" : text;
  } catch (error) {
    out.textContent = String(error);
  }
};

document.getElementById("preset").onchange = () => {
  document.getElementById("urdfText").value = PRESETS[document.getElementById("preset").value];
};

document.getElementById("loadUrdf").onclick = async () => {
  const text = document.getElementById("urdfText").value;
  const st = document.getElementById("urdfStatus");
  try {
    const reply = await bridge.call("/param_server/set_param", { name: "robot_description", value: text });
    st.textContent = reply.result ? `set version ${reply.values.version}` : `error: ${reply.status}`;
    if (reply.result) {
      model = parseUrdf(text);
      jointValues = {};
      populateControls();
      draw();
    }
  } catch (err) {
    st.textContent = String(err);
  }
};

document.getElementById("fetchUrdf").onclick = async () => {
  const st = document.getElementById("urdfStatus");
  try {
    const reply = await bridge.call("/param_server/get_param", { name: "robot_description" });
    if (reply.result && typeof reply.values.value === "string") {
      document.getElementById("urdfText").value = reply.values.value;
      model = parseUrdf(reply.values.value);
      jointValues = {};
      populateControls();
      draw();
      st.textContent = `pulled version ${reply.values.version}`;
    } else {
      st.textContent = `none set (${reply.status})`;
    }
  } catch (err) {
    st.textContent = String(err);
  }
};

document.getElementById("zeroJoints").onclick = () => {
  for (const k of Object.keys(jointValues)) jointValues[k] = 0;
  syncSliders();
  draw();
};

document.getElementById("btnJacobian").onclick = async () => {
  try {
    const reply = await bridge.call("/ik/robot_jacobian", {
      joint_state: buildJointState(),
      endeffector_frame: document.getElementById("eeFrame").value
    });
    showReply(reply);
  } catch (err) {
    showReply({ error: String(err) });
  }
};

async function runStep() {
  const reply = await bridge.call("/ik/solve_robot_step", buildStepArgs());
  showReply(reply);
  if (reply.result && reply.values && reply.values.configuration_solution) {
    applySolution(reply.values.configuration_solution);
  }
  return reply;
}

document.getElementById("btnStep").onclick = async () => {
  try {
    await runStep();
  } catch (err) {
    showReply({ error: String(err) });
  }
};

document.getElementById("btnSolve").onclick = async () => {
  const args = buildStepArgs();
  args.position_tolerance = Number(document.getElementById("posTol").value) || 0.001;
  args.orientation_tolerance = Number(document.getElementById("oriTol").value) || 0.02;
  args.max_iterations = Math.max(1, parseInt(document.getElementById("maxIter").value, 10) || 200);
  try {
    const reply = await bridge.call("/ik/solve_robot", args);
    showReply(reply);
    if (reply.values && reply.values.configuration_solution) {
      applySolution(reply.values.configuration_solution);
    }
  } catch (err) {
    showReply({ error: String(err) });
  }
};

document.getElementById("btnAnim").onclick = () => {
  if (animTimer) {
    clearInterval(animTimer);
    animTimer = null;
    document.getElementById("btnAnim").textContent = "Animate Steps";
    return;
  }
  document.getElementById("btnAnim").textContent = "Stop";
  let busy = false;
  animTimer = setInterval(async () => {
    if (busy) return;
    busy = true;
    try {
      await runStep();
    } catch (err) {
      clearInterval(animTimer);
      animTimer = null;
      document.getElementById("btnAnim").textContent = "Animate Steps";
    } finally {
      busy = false;
    }
  }, 100);
};

canvas.addEventListener("mousedown", (e) => {
  const rect = canvas.getBoundingClientRect();
  const sx = (e.clientX - rect.left) * (canvas.width / rect.width);
  const sy = (e.clientY - rect.top) * (canvas.height / rect.height);
  if (document.getElementById("viewMode").value === "iso") {
    dragging = true;
    lastMouse = [sx, sy];
  } else {
    const p = unprojectClick(sx, sy);
    if (p) {
      if (p[0] !== null) document.getElementById("tx").value = p[0].toFixed(3);
      if (p[1] !== null) document.getElementById("ty").value = p[1].toFixed(3);
      if (p[2] !== null) document.getElementById("tz").value = p[2].toFixed(3);
      draw();
    }
  }
});

window.addEventListener("mousemove", (e) => {
  if (!dragging || !lastMouse) return;
  const rect = canvas.getBoundingClientRect();
  const sx = (e.clientX - rect.left) * (canvas.width / rect.width);
  const sy = (e.clientY - rect.top) * (canvas.height / rect.height);
  camYaw += (sx - lastMouse[0]) * 0.01;
  camPitch = Math.max(-1.4, Math.min(1.4, camPitch + (sy - lastMouse[1]) * 0.01));
  lastMouse = [sx, sy];
  draw();
});

window.addEventListener("mouseup", () => { dragging = false; });
for (const id of ["tx", "ty", "tz", "viewMode", "eeFrame"]) {
  document.getElementById(id).addEventListener("change", draw);
}

document.getElementById("urdfText").value = PRESETS.two_link;
model = parseUrdf(PRESETS.two_link);
populateControls();
draw();
