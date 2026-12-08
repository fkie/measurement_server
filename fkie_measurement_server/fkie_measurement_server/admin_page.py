"""HTML for the admin page (no external resources, no ROS dependency)."""

# Strict CSP: inline script/style only, requests only to the same origin,
# no framing (protects the reset button against clickjacking)
ADMIN_CSP = (
    "default-src 'none'; script-src 'unsafe-inline'; style-src 'unsafe-inline'; "
    "connect-src 'self'; base-uri 'none'; form-action 'none'; frame-ancestors 'none'"
)

ADMIN_HTML = """<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<meta name="referrer" content="no-referrer">
<title>Measurement Server Admin</title>
<style>
  body { font-family: system-ui, sans-serif; max-width: 640px; margin: 2rem auto; padding: 0 1rem; color: #222; }
  h1 { font-size: 1.4rem; }
  h2 { font-size: 1.1rem; margin-top: 2rem; }
  table { border-collapse: collapse; width: 100%; }
  td { padding: 0.3rem 0.5rem; border-bottom: 1px solid #ddd; word-break: break-all; }
  td:first-child { width: 11rem; color: #555; }
  label { display: block; margin: 0.8rem 0 0.3rem; }
  input { padding: 0.4rem; width: 100%; box-sizing: border-box; font-size: 1rem; }
  button { margin-top: 1rem; padding: 0.6rem 1.2rem; font-size: 1rem; cursor: pointer;
           background: #c0392b; color: #fff; border: 0; border-radius: 4px; }
  button:disabled { background: #aaa; cursor: not-allowed; }
  .hint { color: #666; font-size: 0.9rem; margin-top: 0.3rem; }
  #result { margin-top: 1rem; padding: 0.6rem; border-radius: 4px; display: none; white-space: pre-wrap; word-break: break-all; }
  #result.ok { display: block; background: #e6f4ea; color: #1e6b34; }
  #result.err { display: block; background: #fdecea; color: #a12622; }
  #conn { font-size: 0.9rem; }
  #conn.off { color: #a12622; }
</style>
</head>
<body>
<h1>Measurement Server Admin</h1>
<div id="conn">Connecting...</div>

<h2>Status</h2>
<table>
  <tr><td>Name</td><td id="i-name">-</td></tr>
  <tr><td>Version</td><td id="i-version">-</td></tr>
  <tr><td>Mode</td><td id="i-mode">-</td></tr>
  <tr><td>File</td><td id="i-file">-</td></tr>
  <tr><td>Measurements in memory</td><td id="i-count">-</td></tr>
  <tr><td>Live clients</td><td id="i-clients">-</td></tr>
  <tr><td>Reset protected</td><td id="i-protected">-</td></tr>
</table>

<h2>Reset</h2>
<p>Archives the current file, clears the in-memory history and starts a new file.
The archived file is kept.</p>
<label for="reset-id">Reset ID</label>
<input id="reset-id" type="password" autocomplete="off" spellcheck="false">
<div class="hint" id="id-hint"></div>
<button id="reset-btn" type="button">Reset server</button>
<div id="result"></div>

<script>
"use strict";
const $ = (id) => document.getElementById(id);
let playMode = false;

function setText(id, value) {
  $(id).textContent = value === null || value === undefined ? "-" : String(value);
}

function showResult(kind, text) {
  const box = $("result");
  box.className = kind;
  box.textContent = text;
}

async function loadInfo() {
  try {
    const response = await fetch("/info", { cache: "no-store" });
    if (!response.ok) throw new Error("HTTP " + response.status);
    const info = await response.json();
    setText("i-name", info.name);
    setText("i-version", info.version);
    setText("i-mode", info.mode);
    setText("i-file", info.file);
    setText("i-count", info.count);
    setText("i-clients", info.clients);
    setText("i-protected", info.reset_protected ? "yes (reset ID required)" : "no");
    playMode = info.mode === "play";
    $("reset-btn").disabled = playMode;
    $("reset-id").disabled = playMode;
    $("id-hint").textContent = playMode
      ? "Play mode: reset is not available."
      : info.reset_protected
        ? "This server requires a reset ID."
        : "This server does not require a reset ID.";
    $("conn").textContent = "Connected";
    $("conn").className = "";
  } catch (error) {
    $("conn").textContent = "Server not reachable";
    $("conn").className = "off";
  }
}

async function doReset() {
  if (playMode) return;
  if (!confirm("Archive the current file and clear all measurements in memory?")) return;
  const button = $("reset-btn");
  button.disabled = true;
  try {
    const id = $("reset-id").value.trim();
    const headers = {};
    if (id) headers["X-Reset-Id"] = id;
    const response = await fetch("/reset", { method: "POST", headers: headers });
    let data = {};
    try { data = await response.json(); } catch (ignored) { /* no JSON body */ }
    if (response.ok) {
      const archived = data.archived ? data.archived : "nothing (file was empty)";
      showResult("ok", "Reset done. Cleared: " + data.cleared + "\\nArchived: " + archived);
      $("reset-id").value = "";
    } else {
      showResult("err", "Reset failed (" + response.status + "): " + (data.error || "unknown error"));
    }
  } catch (error) {
    showResult("err", "Request failed: " + error.message);
  } finally {
    button.disabled = playMode;
    loadInfo();
  }
}

$("reset-btn").addEventListener("click", doReset);
loadInfo();
setInterval(loadInfo, 3000);
</script>
</body>
</html>
"""
