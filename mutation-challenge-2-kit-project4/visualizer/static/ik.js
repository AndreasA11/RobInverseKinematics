// Project 4: inverse kinematics: a bare page for you to extend. It connects, shows the
// connection status and does one example round trip. Everything else is yours
// to write: the topics and services are in Project 4's spec/IK_API.md.
"use strict";

const bridge = new Bridge();
watchConnection(bridge);  // fills in id="connection"

const canvas = document.getElementById("view");
const ctx = canvas.getContext("2d");

// The example round trip: one service call, raw reply shown as text.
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

// EXTEND HERE: subscribe to a topic your runtime publishes, for example
//   bridge.subscribe("/your_debug_topic", "your/Type", (msg) => { ... })
// or publish to one / call a service, for example
//   bridge.publish("/joint_states", "sensor_msgs/JointState", msg)

function draw() {
  ctx.clearRect(0, 0, canvas.width, canvas.height);
  ctx.fillStyle = "#888";
  ctx.font = "16px system-ui, sans-serif";
  ctx.fillText("EXTEND HERE: draw your arm, its target, or your solver's progress (ik.js, draw()).", 20, 30);
  // EXTEND HERE: your drawing code.
}

draw();
