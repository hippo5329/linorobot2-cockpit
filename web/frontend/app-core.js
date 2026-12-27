// Base controller selects list SILICON (pico, pico2, picow, pico2w, xrp, esp32,
// esp32s3) plus the Sim MCU. A board is a reference design, not a controller:
// the GenDrv is an ESP32, the Yahboom YB-EET01 an ESP32-S3. A config that names
// its board is shown as its silicon, and Save / Start 1-Click send the board's
// name back while that silicon is still the one selected -- so loading the
// GenDrv design and pressing Save does not rename it to "esp32".
const BOARD_SILICON = { gendrv: "esp32", yb_eet01: "esp32s3" };
// A config that names its BOARD as its controller also says its silicon (`mcu:`); learn it
// whenever one loads, so a board this table never heard of (makerspet_mini -> esp32) is
// still its silicon. Without this the controller select went blank on makerspet_mini, and
// the board-action guard, handed an empty controller, waved a no-board Bringup through.
// Not the Sim MCU's `mcu: host`: the selects list it as "sim", and learning sim -> host blanked
// them on bare_sim (no option "host"), so the flash env fell back to pico2 and the ADC card
// said "pico2 has no hardware DAC" on a robot with no board at all.
function learnBoardSilicon(board, mcu) {
  const b = String(board || "").toLowerCase(), m = String(mcu || "").toLowerCase();
  if (b && m && b !== m && m !== "host") BOARD_SILICON[b] = m;
}
let loadedControllerName = null;
function siliconOf(name) {
  const n = String(name || "").toLowerCase();
  return BOARD_SILICON[n] || n;
}
// The option of a controller select that stands for `name`: its own entry, else its
// silicon's (a design's controller, gendrv, is an esp32 board); null when neither is listed.
function controllerOption(sel, name) {
  if (!sel || !name) return null;
  const opts = [...sel.options].map((o) => o.value);
  if (opts.includes(name)) return name;
  const sil = typeof siliconOf === "function" ? siliconOf(name) : null;
  return sil && opts.includes(sil) ? sil : null;
}

function controllerForRun(selected) {
  return loadedControllerName && siliconOf(loadedControllerName) === selected ? loadedControllerName : selected;
}
// What Save writes into the robot's config. The Sim MCU is its own robot
// (bare_sim), so a Save while on it writes bare_sim -- never `sim` into the
// robot you had (that leak renamed pico2_mecanum's controller once).
function controllerForSave(selected) {
  return controllerForRun(selected);
}

// Linorobot2 Cockpit frontend. Vanilla JS, no build step, no framework.
//
// The UI names a server-side ACTION plus structured args (see runCommand below
// and web/backend/actions.py); the server owns the command text and refuses raw
// command strings unless COCKPIT_ALLOW_RAW_EXEC is set. SSE streams carry the
// output back. This replaced the older "the browser builds a bash string, the
// server just runs it" design.
//
// Originally one ~7.7k-line file, now split into ordered CLASSIC scripts (not ES
// modules) that share a single global scope, loaded by index.html in this order:
//   app-core -> app-setup -> app-agent-bringup -> app-nav-viz -> app-studio ->
//   app-workflow -> app-hardware -> app-adc -> app-presets
// Order matters: a later file may call a function declared in an earlier one at
// load time, but not the reverse -- function declarations hoist only within
// their own script. Cross-file calls therefore always point backward in this
// list, and event/timer callbacks (deferred to after every script has loaded)
// may call anything.

const state = {
  config: null,
  status: null,
  mainBusy: false,
  agentBusy: false,
  robot_name: "linorobot2",
  robots: [],
  git_branch: "",
  git_branches: [],
};

// ---------- access token ----------
// Every write to /api/ needs the per-install token (web/backend/access.py).
// It arrives once in the URL the supervisor prints at start (?token=...), is
// kept in this browser, and rides on every same-origin /api request as a
// header. A 401 raises a banner asking for it.
const TOKEN_KEY = "cockpit_token";
(function bootstrapToken() {
  try {
    const url = new URL(window.location.href);
    const t = url.searchParams.get("token");
    if (t) {
      localStorage.setItem(TOKEN_KEY, t);
      url.searchParams.delete("token");
      history.replaceState(null, "", url.pathname + url.search + url.hash);
    }
  } catch { /* storage or URL unavailable: the banner will ask */ }
})();
function cockpitToken() {
  try { return localStorage.getItem(TOKEN_KEY) || ""; } catch { return ""; }
}
// A one-shot ticket for an EventSource stream. EventSource cannot set the
// token header, so instead of putting the long-lived token in the stream URL
// (where it lands in server and proxy logs), we spend a minute-long ticket the
// backend mints for us -- the POST below carries the real token in its header.
async function streamTicket() {
  try {
    const r = await fetch("/api/stream_ticket", { method: "POST" });
    if (r.ok) return (await r.json()).ticket || "";
  } catch { /* fall through: caller opens without a ticket, banner will ask */ }
  return "";
}
function showTokenBanner() {
  if (document.getElementById("token-banner")) return;
  const bar = document.createElement("div");
  bar.id = "token-banner";
  bar.className = "token-banner";
  bar.innerHTML =
    '<span>This cockpit needs its access token. It is in the URL the supervisor printed at start ' +
    '(<code>docker compose logs</code>) and in <code>~/linorobot2-config/.cockpit_token</code>.</span>' +
    '<input id="token-input" type="password" placeholder="paste token" autocomplete="off">' +
    '<button type="button" id="token-save" class="btn btn-primary btn-sm">Use token</button>';
  document.body.prepend(bar);
  const save = () => {
    const v = (document.getElementById("token-input").value || "").trim();
    if (!v) return;
    try { localStorage.setItem(TOKEN_KEY, v); } catch { /* ignore */ }
    window.location.reload();
  };
  document.getElementById("token-save").addEventListener("click", save);
  document.getElementById("token-input").addEventListener("keydown", (e) => { if (e.key === "Enter") save(); });
}
const _nativeFetch = window.fetch.bind(window);
window.fetch = function (input, init) {
  const url = typeof input === "string" ? input : (input && input.url) || "";
  const isApi = url.startsWith("/api/") || url.startsWith(window.location.origin + "/api/");
  if (!isApi) return _nativeFetch(input, init);
  const opts = Object.assign({}, init || {});
  const headers = new Headers(opts.headers || (input instanceof Request ? input.headers : undefined));
  const tok = cockpitToken();
  if (tok) headers.set("X-Cockpit-Token", tok);
  opts.headers = headers;
  return _nativeFetch(input, opts).then((r) => {
    if (r.status === 401) showTokenBanner();
    return r;
  });
};

// A banner with the one thing to do next. Used when a run fails in a way
// the user has to fix at the bench (a flash that did not take), where the
// answer otherwise sits in grey monospace at the bottom of the console.
function showActionBanner(title, detail) {
  hideActionBanner();
  const bar = document.createElement("div");
  bar.id = "action-banner";
  bar.className = "action-banner";
  bar.innerHTML = `<strong>${escapeHtml(title)}</strong>` +
    (detail ? `<span>${escapeHtml(detail)}</span>` : "") +
    '<button type="button" id="action-banner-close" class="btn btn-secondary btn-sm" aria-label="Dismiss">Dismiss</button>';
  document.body.prepend(bar);
  document.getElementById("action-banner-close").addEventListener("click", hideActionBanner);
  bar.scrollIntoView({ block: "start" });
}
function hideActionBanner() {
  document.getElementById("action-banner")?.remove();
}

// An action that writes to a board -- flash, 1-Click, an app switch -- needs the
// board on the bus to be the silicon the design builds for. Anything else (any
// reference design, any edit, a build) needs no board at all, so this is asked
// only at the moment of the action, with the controller that action will use,
// rather than by filtering what can be chosen. The status endpoint judges it
// from the one vid/pid table the flasher's own guard uses, and only on decisive
// evidence (an ESP32 behind a USB bridge never blocks). flash_mcu.py still
// refuses on its own: this is the warning before the request, not the only wall.
// A generated robot -- a bare module (`bare_<silicon>`) or the Sim MCU (`bare_sim`) -- as
// opposed to a real one: a reference design, or a robot the user saved. Only a generated
// robot may fall back to the Sim MCU when no board is attached.
// A base controller built into the robot computer (the UNO Q's STM32): on its UART and SWD,
// never on USB, whatever the bus shows.
function controllerIsOnboard(s) {
  const bc = (s && s.base_controller) || {};
  return siliconOf(bc.mcu || bc.name || (s && s.controller)) === "unoq";
}
function isGeneratedRobot(name) {
  return !name || /^bare_/.test(String(name));
}
async function boardMatchesOrWarn(controller, action) {
  if (String(controller || "").toLowerCase() === "sim") {
    // The Sim MCU is fine for a simulated robot; a REAL robot (built from a design) never runs
    // on it. Before this, an action with controller "sim" skipped every check, and a robot
    // built from a design sent --controller sim (the pipeline refused it: [SIM REFUSED]).
    if (!activeRobotIsReal()) return true;
    const title = `${action} blocked: a real robot does not run on the Sim MCU.`;
    const detail = `${state.robot_name} is built from a reference design, so it simulates nothing. ` +
      `Pick its own controller (MCU & Sim) and plug in its board, or pick the Sim MCU robot (bare_sim).`;
    logLine(`⚠️ [SIM REFUSED] ${title} ${detail}`);
    showActionBanner(title, detail);
    return false;
  }
  // An unknown or empty controller is no licence: a real robot still needs its board.
  if (!controller && !activeRobotIsReal()) return true;
  controller = controller || loadedControllerName || "";
  let mm = null, s = null;
  try {
    s = await fetch(`/api/status?controller=${encodeURIComponent(controller)}`).then((r) => r.json());
    mm = s && s.mcu_mismatch;
  } catch (e) {
    return true;   // no answer is no evidence; the flasher's guard still stands
  }
  // A real robot with NO board attached is refused too, not run on the Sim MCU in its
  // place: a reference design is a real robot, selectable without its board, but its
  // actions need that board (user, 2026-10-06). A 1-Click pressed on one ran bare_sim.
  // A Wi-Fi robot (micro-ROS over udp4) has no board on this machine's bus at all: it is
  // reached over the air, and its Bringup must not be refused for that (2026-10-15, a tracked robot).
  if (!mm && s && s.board_on_bus === false && !s.mcu_detected && !s.board_on_wifi && activeRobotIsReal()) {
    const want = siliconOf(controller);
    const title = `${action} blocked: no board attached.`;
    const detail = `${state.robot_name} is a real robot: ${action} runs it on its own ${want} board, ` +
      `and nothing is plugged in. Nothing was sent. Plug in its board, or pick the Sim MCU robot ` +
      `(bare_sim) to try the stack without hardware. Editing the design needs no board.`;
    logLine(`⚠️ [NO BOARD] ${title} ${detail}`);
    showActionBanner(title, detail);
    return false;
  }
  if (!mm) return true;
  const title = `${action} blocked: the board does not match this design.`;
  const detail = `${mm.controller} builds for ${mm.expected}, but the board on the bus is ` +
    `${mm.detected} (${mm.chip}). Nothing was sent. Plug in a ${mm.expected} board to ${action.toLowerCase()} ` +
    `this design, or pick a design for the board you have. Editing the design needs no board.`;
  logLine(`⚠️ [MCU MISMATCH] ${title} ${detail}`);
  showActionBanner(title, detail);
  return false;
}

// A git value worth painting. The Docker image carries no .git, so the
// backend answers "unknown"; a chip that can only ever say that is hidden
// (hideGitChips) rather than shown.
function knownGit(v) {
  return Boolean(v) && !["unknown", "no-git", "none", ""].includes(String(v).trim().toLowerCase());
}
// The build's version as the user should read it. `rc-20261221.1` stays `rc-20261221.1`:
// the header badge used to prepend a `v` to everything, so an rc build read `vrc-...` --
// misread three ways in one walkthrough (Sim MCU, 2026-12-21). A bare date gets the `v`.
function buildVersionText(v) {
  const s = String(v || "").trim();
  if (!s) return "…";
  if (/^v/i.test(s) || /^rc-/i.test(s)) return s;
  return `v${s}`;
}
function hideGitChips() {
  document.getElementById("git-version-badge")?.closest(".git-version-row")?.setAttribute("hidden", "");
  document.getElementById("hdr-git-branch")?.parentElement?.setAttribute("hidden", "");
}

const consolePane = document.getElementById("console-pane");
const consoleTitle = document.getElementById("console-title");
const consoleWrap = document.getElementById("console-wrap");

function escapeHtml(value) {
  return String(value == null ? "" : value)
    .replace(/&/g, "&amp;")
    .replace(/</g, "&lt;")
    .replace(/>/g, "&gt;")
    .replace(/"/g, "&quot;")
    .replace(/'/g, "&#39;");
}

function toggleConsole(forceCollapse) {
  if (!consoleWrap) return;
  const willCollapse = typeof forceCollapse === "boolean" ? forceCollapse : !consoleWrap.classList.contains("collapsed");
  if (willCollapse) {
    consoleWrap.classList.add("collapsed");
    document.body.classList.add("console-collapsed");
  } else {
    consoleWrap.classList.remove("collapsed");
    document.body.classList.remove("console-collapsed");
    if (consolePane) {
      consolePane.scrollTop = consolePane.scrollHeight;
    }
  }

  const iconElem = document.getElementById("console-collapse-icon");
  const labelElem = document.getElementById("console-collapse-label");
  const btnCollapse = document.getElementById("console-collapse");
  if (iconElem) iconElem.textContent = willCollapse ? "▲" : "_";
  if (labelElem) labelElem.textContent = willCollapse ? "Expand" : "1-Line";
  if (btnCollapse) {
    btnCollapse.title = willCollapse ? "Expand terminal window" : "Shrink terminal into one line";
  }
}

// The dock starts hidden (console-hidden in the markup): the fixed bottom bar covered
// the landing page's lowest cards even when empty and folded (pi5 walkthrough,
// 2026-12-21: at 1440x900 the folded dock's 34px sat over the Sim Mode card's tiles).
// It appears the moment something runs -- every run path goes through openTerminal().
// logLine() deliberately does NOT reveal it: startup status syncs log a line, and a
// dock that pops up on load covers the page exactly like the old folded one did.
function showConsoleDock() {
  if (consoleWrap) consoleWrap.classList.remove("console-hidden");
}

function openTerminal(title) {
  if (title) {
    setConsoleTitle(title);
  }
  showConsoleDock();
  if (consoleWrap && consoleWrap.classList.contains("collapsed")) {
    toggleConsole(false);
  }
  if (consolePane) {
    consolePane.scrollTop = consolePane.scrollHeight;
  }
}

// The pane used to be a plain append onto the pane's textContent, which copies
// the entire buffer on every line and then reads scrollHeight, forcing a
// synchronous layout each time. That is quadratic, and a chatty slot makes it
// fatal: the micro-ROS agent emits a few hundred lines a second against a 50 Hz
// board, and on a fresh Jazzy box the tab pegged a core for 23 of its 24
// minutes of life. Timers stopped firing, so the 1-Click chain simply stopped
// between two steps -- no error, no failed request, nothing in any log.
// Keep a bounded ring buffer and repaint on a timer instead, so console volume
// can never starve the chain that is driving the robot.
const CONSOLE_MAX_LINES = 2000;
const CONSOLE_FLUSH_MS = 100;
const consoleLines = [];
let consoleFlushTimer = null;

function flushConsole() {
  consoleFlushTimer = null;
  if (!consolePane) return;
  consolePane.textContent = consoleLines.length ? consoleLines.join("\n") + "\n" : "";
  consolePane.scrollTop = consolePane.scrollHeight;
}

// setTimeout, not requestAnimationFrame: rAF does not fire in a background tab,
// and a user who switches away mid-SLAM must still get the log when they come
// back. Background throttling clamps this to ~1 Hz, which is plenty.
function queueConsoleFlush() {
  if (consoleFlushTimer !== null) return;
  consoleFlushTimer = setTimeout(flushConsole, CONSOLE_FLUSH_MS);
}

function logLine(text) {
  const lineStr = String(text);
  consoleLines.push(lineStr);
  if (consoleLines.length > CONSOLE_MAX_LINES) {
    consoleLines.splice(0, consoleLines.length - CONSOLE_MAX_LINES);
  }
  const lastLineElem = document.getElementById("console-last-line");
  if (lastLineElem) {
    lastLineElem.textContent = lineStr;
  }
  queueConsoleFlush();
}

function clearConsole() {
  consoleLines.length = 0;
  const lastLineElem = document.getElementById("console-last-line");
  if (lastLineElem) {
    lastLineElem.textContent = "";
  }
  queueConsoleFlush();
}

function setConsoleTitle(title) {
  consoleTitle.textContent = title;
}

const btnConsoleClear = document.getElementById("console-clear");
if (btnConsoleClear) {
  btnConsoleClear.addEventListener("click", (e) => {
    e.stopPropagation();
    clearConsole();
  });
}

const btnConsoleCollapse = document.getElementById("console-collapse");
if (btnConsoleCollapse) {
  btnConsoleCollapse.addEventListener("click", (e) => {
    e.stopPropagation();
    toggleConsole();
  });
}

const consoleHeader = document.getElementById("console-header");
if (consoleHeader) {
  consoleHeader.addEventListener("click", () => {
    toggleConsole();
  });
}

// ---------- tabs ----------
document.querySelectorAll(".tab-btn").forEach((btn) => {
  btn.addEventListener("click", () => {
    document.querySelectorAll(".tab-btn").forEach((b) => b.classList.remove("active"));
    document.querySelectorAll(".tab-pane").forEach((p) => p.classList.remove("active"));
    btn.classList.add("active");
    document.getElementById("tab-" + btn.dataset.tab).classList.add("active");
    // The config repo's state is asked for when its tab opens, not on the
    // status poll: `git status` on a bind mount is not free every two seconds.
    if (btn.dataset.tab === "settings") refreshConfigGit();
  });
});

// ---------- the config directory and its git repo ----------
// The user's robot configs are their own repository (scripts/cockpit_paths.py
// seeds and `git init`s it). Until this card there was nowhere in the UI that
// said where it is or let anyone record a change, so a robot tuned through
// Config Studio just accumulated uncommitted edits.
async function refreshConfigGit() {
  const pill = document.getElementById("config-git-pill");
  const pathEl = document.getElementById("config-dir-path");
  const detail = document.getElementById("config-git-detail");
  const changes = document.getElementById("config-git-changes");
  const commitBtn = document.getElementById("btn-config-commit");
  if (!pill || !pathEl) return;
  try {
    const g = await fetch("/api/config/git").then((r) => r.json());
    pathEl.textContent = g.path || "(unknown)";
    changes.style.display = "none";
    changes.textContent = "";
    if (!g.git_available) {
      pill.textContent = "no git";
      pill.className = "pill pill-unknown";
      detail.textContent = "git is not installed here, so the configs are files without a history.";
      if (commitBtn) commitBtn.disabled = true;
      return;
    }
    if (!g.is_repo) {
      pill.textContent = "not a repo";
      pill.className = "pill pill-unknown";
      detail.textContent = "This directory is not a git repository.";
      if (commitBtn) commitBtn.disabled = true;
      return;
    }
    if (commitBtn) commitBtn.disabled = !g.dirty;
    const last = g.last_commit ? ` Last commit: ${g.last_commit}.` : "";
    if (g.dirty) {
      pill.textContent = `${g.changes.length} uncommitted`;
      pill.className = "pill pill-off";
      detail.textContent = `Branch ${g.branch || "?"}.${last}`;
      changes.textContent = g.changes.join("\n");
      changes.style.display = "block";
    } else {
      pill.textContent = "clean";
      pill.className = "pill pill-ok";
      detail.textContent = `Branch ${g.branch || "?"}.${last}`;
    }
  } catch (e) {
    pill.textContent = "unavailable";
    pill.className = "pill pill-unknown";
    detail.textContent = String(e);
  }
}

document.getElementById("btn-config-git-refresh")?.addEventListener("click", refreshConfigGit);
document.getElementById("btn-config-commit")?.addEventListener("click", async () => {
  const input = document.getElementById("config-commit-message");
  const btn = document.getElementById("btn-config-commit");
  const detail = document.getElementById("config-git-detail");
  if (btn) btn.disabled = true;
  try {
    const res = await fetch("/api/config/commit", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ message: (input?.value || "").trim() }),
    }).then((r) => r.json());
    if (res.status === "ok") {
      if (input) input.value = "";
      logLine(`[console] config committed: ${res.detail}`);
    } else if (res.status === "noop") {
      logLine(`[console] ${res.detail}`);
    } else {
      logLine(`[console] commit failed: ${res.detail || res.error || "unknown error"}`);
      if (detail) detail.textContent = res.detail || "Commit failed.";
    }
  } catch (e) {
    logLine(`[console] commit failed: ${e}`);
  }
  refreshConfigGit();
});

// ---------- generic SSE command runner ----------
// slot: "main" -> /api/exec ; "agent" -> /api/agent/exec
//
// `spec` names WHAT to run; the server owns the command text (web/backend/
// actions.py). It is one of:
//   { action: "agent_start", args: {...} }   a named server-side action
//   { handle: "..." }                        a command another endpoint prepared
//   "some shell string"                      legacy raw (server refuses it unless
//                                            COCKPIT_ALLOW_RAW_EXEC is set)
function runCommand(spec, { slot = "main", title = "Running", action, onDone, onLine } = {}) {
  const endpoint = slot === "agent" ? "/api/agent/exec" : (slot === "bringup" ? "/api/bringup/exec" : "/api/exec");
  openTerminal(title);
  logLine(`$ [${slot}] ${title}`);
  let body;
  if (typeof spec === "string") body = { command: spec, slot };
  else if (spec && spec.handle) body = { action: "prepared", handle: spec.handle, slot };
  else if (spec && spec.action) body = { action: spec.action, args: spec.args || {}, slot };
  else body = { slot };
  return fetch(endpoint, {
    method: "POST",
    headers: { "Content-Type": "application/json" },
    body: JSON.stringify(body),
  }).then(async (response) => {
    if (response.status === 409) {
      logLine("[console] that slot is already busy -- stop the running action first.");
      if (onDone) onDone(-1);
      return;
    }
    if (!response.ok || !response.body) {
      logLine(`[console] failed to start: HTTP ${response.status}`);
      if (onDone) onDone(-1);
      return;
    }
    const reader = response.body.getReader();
    const decoder = new TextDecoder();
    let buf = "";
    // onDone fires exactly once. A stream that closes without its done event (a
    // dropped tunnel), or whose last event has no blank line after it, left the
    // caller waiting for ever: the LiDAR bring-up step hung on "Preparing micro-ROS
    // agent" after AGENT_FOUND, and every bring-up button was dead until a reload
    // (2026-10-16, a UNO Q robot over Wi-Fi).
    let ended = false;
    const finish = (code) => {
      if (ended) return;
      ended = true;
      if (onDone) onDone(code);
    };
    const handle = (frames) => {
      for (const frame of frames) {
        const evMatch = frame.match(/^event: (.+)$/m);
        const dataMatch = frame.match(/^data: (.+)$/m);
        if (!dataMatch) continue;
        const evType = evMatch ? evMatch[1] : "message";
        let payload;
        try {
          payload = JSON.parse(dataMatch[1]);
        } catch {
          continue;
        }
        if (evType === "output") {
          const prefix = (slot !== "main") ? `[${slot}] ` : "";
          logLine(`${prefix}${payload.line}`);
          if (onLine) onLine(payload.line);
        } else if (evType === "done") {
          logLine(`[console] exited with code ${payload.exit_code}`);
          finish(payload.exit_code);
        }
      }
    };
    try {
      while (true) {
        const { value, done } = await reader.read();
        if (done) break;
        buf += decoder.decode(value, { stream: true });
        const frames = buf.split("\n\n");
        buf = frames.pop();
        handle(frames);
      }
      handle([buf + decoder.decode()]);
    } catch (e) {
      if (!ended) logLine(`[console] the stream broke: ${e.message}`);
      finish(-1);
      throw e;
    }
    if (!ended) logLine("[console] the stream closed without an exit code");
    finish(-1);
  }, (e) => {
    logLine(`[console] failed to start: ${e.message}`);
    if (onDone) onDone(-1);
    throw e;
  });
}

function killSlot(slot) {
  const endpoint = slot === "agent" ? "/api/agent/kill" : (slot === "bringup" ? "/api/bringup/kill" : "/api/kill");
  return fetch(endpoint, {
    method: "POST",
    headers: { "Content-Type": "application/json" },
    body: JSON.stringify({ slot }),
  });
}

// pairs up a Start/Stop button with a command builder for long-running actions
// What a page should say about one part of the robot's stack (bringup, slam,
// nav2), from /api/status: `stack` is what a 1-Click run left running
// (scripts/robot_stack.py), `liveness[tag]` whether its processes are up at all.
// The pipeline's stack is not this backend's child, so before this the SLAM &
// Nav page offered "Start SLAM" with Stop greyed out over a SLAM that was running.
function stackPartState(tag, s) {
  const rec = ((s && s.stack) || []).find((e) => e && e.tag === tag);
  const live = Boolean(s && s.liveness && s.liveness[tag]);
  if (rec) {
    const since = rec.started ? ` since ${new Date(rec.started * 1000).toLocaleTimeString()}` : "";
    return { running: true, stoppable: true, level: "ok",
             text: `Running — left up by a 1-Click run${since}` };
  }
  // "Started from this cockpit" is the part's OWN runner: Nav2 runs in "nav", the
  // Bringup tab's bringup in "bringup", SLAM in "main". All three were judged by
  // main_busy, so Nav2 read as stoppable while only SLAM was running.
  const busy = tag === "nav2" ? s.nav_busy : (tag === "bringup" ? s.bringup_busy_console : s.main_busy);
  if (live && busy) {
    return { running: true, stoppable: true, level: "ok", text: "Running (started from this cockpit)" };
  }
  if (live) {
    return { running: true, stoppable: false, level: "warn",
             text: "Running, but not started by the cockpit — stop it where it was started" };
  }
  return { running: false, stoppable: false, level: "idle", text: "Not running" };
}

// Start/Stop pairs whose buttons follow the real stack, synced on every status poll.
const stackWirings = [];

function syncStackButtons(s) {
  for (const w of stackWirings) {
    const st = stackPartState(w.stackTag, s);
    if (w.stateEl) {
      w.stateEl.textContent = st.text;
      w.stateEl.className = `badge-pill badge-${st.level} stack-state`;
    }
    // A start in flight owns its buttons until it ends: the probe can lag the launch.
    if (w.ownRun) continue;
    w.startBtn.disabled = st.running;
    w.stopBtn.disabled = !st.stoppable;
  }
}

function wireStartStop({ startBtn, stopBtn, slot, title, buildCommand, needsAgent, needsBringup, stackTag, stateEl }) {
  const wiring = { startBtn, stopBtn, stackTag, stateEl, ownRun: false };
  if (stackTag && stateEl) stackWirings.push(wiring);
  startBtn.addEventListener("click", async () => {
    startBtn.disabled = true;
    wiring.ownRun = true;
    try {
      if (needsBringup) {
        await ensureBringupRunning(title);
      } else if (needsAgent) {
        await ensureAgentRunning();
      }
      const command = await buildCommand();
      stopBtn.disabled = false;
      runCommand(command, {
        slot,
        title,
        onDone: () => {
          wiring.ownRun = false;
          startBtn.disabled = false;
          stopBtn.disabled = true;
        },
      });
    } catch (err) {
      console.error(`Failed to start ${title}:`, err);
      logLine(`[console] ✖ Failed to start ${title}: ${err.message || err}`);
      wiring.ownRun = false;
      startBtn.disabled = false;
      stopBtn.disabled = true;
    }
  });
  stopBtn.addEventListener("click", async () => {
    killSlot(slot);
    // A 1-Click run leaves bringup, SLAM and Nav2 running on purpose, and they
    // are not this backend's children -- the pipeline started them and exited.
    // Stop has to reach those too, or the button only appears to work.
    if (stackTag) {
      try {
        await fetch("/api/stack/stop", {
          method: "POST",
          headers: { "Content-Type": "application/json" },
          body: JSON.stringify({ tag: stackTag }),
        });
      } catch (err) {
        console.warn(`stack stop (${stackTag}):`, err);
      }
      // Show what is running now, not what was running when the poll last ran.
      if (typeof refreshStatus === "function") refreshStatus();
    }
  });
}

// ---------- workspace / ros-env prefix ----------
function getDistro() {
  return (state.config && state.config.ros_distro) || (state.status && state.status.ros_distro) || "lyrical";
}

function envPrefix() {
  const distro = getDistro();
  const ws = (state.config && state.config.workspace_path) || "~/linorobot2_ws";
  // Service replies are dropped when rmw_fastrtps cannot match the response
  // writer to the client's reader inside max_blocking_time (100 ms by default),
  // which strands nav2's lifecycle manager mid-transition. The XML raises that
  // ceiling for service endpoints only -- see config/fastdds_service_qos.xml.
  // Everything nav2/SLAM is launched through here, not through server.py's
  // ros_env_prefix(), so the export has to live in this string too.
  const webDir = (state.status && state.status.web_dir) || "";
  const qosPrefix = webDir
    ? `export FASTDDS_DEFAULT_PROFILES_FILE=${webDir}/../config/fastdds_service_qos.xml; `
    : "";
  return qosPrefix +
         `export PATH=/usr/bin:$PATH; export ROS_DISTRO=${distro}; ` +
         `if [ -f /opt/ros/${distro}/setup.bash ]; then source /opt/ros/${distro}/setup.bash 2>/dev/null || true; ` +
         `elif [ -f /opt/ros/jazzy/setup.bash ]; then source /opt/ros/jazzy/setup.bash 2>/dev/null || true; ` +
         `elif [ -f /opt/ros/rolling/setup.bash ]; then source /opt/ros/rolling/setup.bash 2>/dev/null || true; ` +
         `fi; ` +
         `[ -f ${ws}/install/setup.bash ] && source ${ws}/install/setup.bash 2>/dev/null || true; `;
}

function gitCloneDistroSnippet(repoUrl, targetDir) {
  const distro = getDistro();
  return `[ -d ${targetDir} ] || git clone -b ${distro} ${repoUrl} ${targetDir} 2>/dev/null || ` +
         `git clone -b main ${repoUrl} ${targetDir} 2>/dev/null || ` +
         `git clone -b jazzy ${repoUrl} ${targetDir} 2>/dev/null || ` +
         `git clone ${repoUrl} ${targetDir}`;
}

function ws() {
  return (state.config && state.config.workspace_path) || "~/linorobot2_ws";
}

// ---------- status polling ----------
// Bumped by selectRobot() when it asks for a robot and again when the server
// has switched. A poll sent before that answers with the OLD robot, and it
// landed after the switch: state.robot_name went back to bare_sim while Tabs
// 1-5 were being filled for bare_pico2, so every check made then (the Sim MCU
// guards among them) judged the wrong robot. Such a response is dropped whole;
// selectRobot() polls again when it is done.
let robotEpoch = 0;
// The discovery readouts (header badge, landing card, status pill): what the bus says,
// and nothing else. The landing card used to ship the first board a reference build
// happened to use ("Raspberry Pi Pico 2 (RP2350)") as its placeholder, so an ESP32-S3
// robot announced the wrong board from its first screen until the first poll landed
// (pi5 walkthrough, 2026-12-21). With nothing detected the card says it is scanning;
// it never names a board the bus did not.
function updateMcuDiscoveryCard(s) {
  const mcuBadge = document.getElementById("hdr-detected-mcu-badge");
  const mcuIdBadge = document.getElementById("hdr-board-id-badge");
  const baseMcuName = document.getElementById("base-detected-mcu-name");
  const baseMcuDesc = document.getElementById("base-detected-mcu-desc");
  const baseMcuPill = document.getElementById("base-mcu-status-pill");
  if (!s || !(s.detected_mcu || s.controller)) {
    if (mcuBadge) {
      mcuBadge.textContent = "Scanning...";
      mcuBadge.title = "Auto-detected MCU: waiting for the first status poll";
    }
    if (mcuIdBadge) mcuIdBadge.hidden = true;
    if (baseMcuName) baseMcuName.textContent = "Scanning...";
    if (baseMcuDesc) baseMcuDesc.innerHTML = "Waiting for the first status poll — no board is named yet.";
    if (baseMcuPill) {
      baseMcuPill.textContent = "Scanning...";
      baseMcuPill.className = "pill pill-unknown";
    }
    return;
  }
  const detectedMcu = s.detected_mcu || s.controller;
  const detectedChip = s.detected_chip || detectedMcu;
  // The board's own name for itself, when it has one. The VID:PID above says
  // which KIND of part is plugged in; this says WHICH ONE, which is the only
  // thing that tells two identical boards apart on one bench. The key is the
  // claim and the two are never merged: `uid` is the silicon's own id (RP2350
  // chip info, ESP32 eFuse MAC), `flashid` is the external flash chip's, all
  // an RP2040 has to offer -- it moves with the flash, not the MCU.
  const bid = s.board_id;
  const idKind = bid && bid.kind === "flashid" ? "flash" : "chip";
  const idLabel = bid ? `${idKind} ${bid.id}` : "";
  if (mcuBadge) {
    mcuBadge.textContent = detectedChip;
    mcuBadge.title = bid
      ? `Auto-detected MCU: ${detectedMcu} (${detectedChip})\n` +
        (bid.kind === "flashid"
          ? `Flash chip id ${bid.id} — this RP2040 has no id of its own, so this names the board but moves if the flash is replaced.`
          : `Chip uid ${bid.id} — burned into the silicon.`) +
        (bid.confirmed ? "" : " (from a flash this host did not hear confirmed)")
      : `Auto-detected MCU: ${detectedMcu} (${detectedChip})`;
  }
  if (mcuIdBadge) {
    mcuIdBadge.textContent = idLabel;
    mcuIdBadge.hidden = !bid;
    if (mcuBadge) mcuIdBadge.title = mcuBadge.title;
  }
  if (baseMcuName) {
    baseMcuName.textContent = detectedChip;
  }
  const busPorts = (s.ports && s.ports.local_ports) || [];
  const busWhere = "this robot computer";
  if (baseMcuDesc) {
    const lp = busPorts.find(p => p.mcu_hint === detectedMcu) || busPorts[0];
    if (s.mcu_detected && lp) {
      baseMcuDesc.innerHTML = `Probed via USB sysfs VID:PID <code>${lp.vid || ""}:${lp.pid || ""}</code> on <code>${lp.path}</code> at ${escapeHtml(busWhere)} (${lp.product || lp.chip}).`;
    } else if (s.mcu_onboard) {
      // Built into this computer (the UNO Q's STM32): never on USB, so neither a VID:PID
      // nor a board waiting in its USB bootloader has anything to do with it.
      baseMcuDesc.innerHTML = `On this board, not on USB: <b>${escapeHtml(detectedChip)}</b>, the ` +
        `board's own base controller, wired to ${escapeHtml(busWhere)} over its internal UART ` +
        `<code>${escapeHtml(s.detected_port || "")}</code> (micro-ROS) and flashed over SWD.`;
    } else if (controllerIsOnboard(s)) {
      baseMcuDesc.innerHTML = `This robot's base controller is the UNO Q's on-board STM32, reached ` +
        `over the board's internal UART (<code>/dev/ttyHS1</code>) and SWD — never USB — and ` +
        `${escapeHtml(busWhere)} does not identify as a UNO Q. Open this cockpit on the UNO Q itself.`;
    } else if (String(s.controller || "").toLowerCase() === "sim") {
      baseMcuDesc.innerHTML = `The <b>Sim MCU</b>: the firmware runs on ${escapeHtml(busWhere)}, ` +
        `so there is no board to probe. Plug one in to flash and run it.`;
    } else if (s.board_on_wifi) {
      baseMcuDesc.innerHTML = `This robot's board is reached over <b>Wi-Fi</b> (micro-ROS over udp4), ` +
        `not USB: nothing on the bus is expected. Showing the controller from your robot config ` +
        `(<code>${escapeHtml(detectedMcu)}</code>).`;
    } else {
      // Nothing answered. Say that, and clear the probe line -- leaving the
      // previous poll's VID:PID under a heading that says "Auto-Detected"
      // presents a configured fallback as a live reading. This is the
      // normal state while a board sits in BOOTSEL, i.e. mid-flash.
      baseMcuDesc.innerHTML = `No board is answering on the USB bus right now — showing the ` +
        `controller from your robot config (<code>${escapeHtml(detectedMcu)}</code>), not a probe ` +
        `result. This is expected while a board is in BOOTSEL during flashing.`;
    }
  }
  if (baseMcuName) {
    baseMcuName.textContent = s.mcu_detected ? detectedChip : `${detectedMcu} (from config — nothing detected)`;
  }
  if (baseMcuPill) {
    const lp = busPorts.find(p => p.mcu_hint === detectedMcu) || busPorts[0];
    if (lp) {
      baseMcuPill.textContent = lp.busy ? "In Use / Busy" : "Online & Free";
      baseMcuPill.className = "pill " + (lp.busy ? "pill-busy" : "pill-ok");
    } else if (s.mcu_onboard) {
      baseMcuPill.textContent = "On board (UART / SWD)";
      baseMcuPill.className = "pill pill-ok";
    } else if (s.board_on_wifi) {
      baseMcuPill.textContent = "Over Wi-Fi";
      baseMcuPill.className = "pill pill-unknown";
    } else {
      baseMcuPill.textContent = "Offline / Not Connected";
      baseMcuPill.className = "pill pill-unknown";
    }
  }
}

async function refreshStatus() {
  const epoch = robotEpoch;
  try {
    // Tell the server which controller 1-Click would actually run, so the
    // board-mismatch verdict it computes is about the run the user would get
    // -- not about the config's base_controller, which a Reference Build
    // preset can leave behind.
    // Only once that select holds the robot's own controller: until the first answer syncs it,
    // it shows the markup's pico2, and a UNO Q robot's page flashed "pico2 builds for RP2350,
    // but the board on the bus is STM32U585" on every load. Without a hint the server judges
    // the robot's config.
    const sel = document.getElementById("cockpit-target-select");
    const q = state._ctrlSelSynced && sel && sel.value ? `?controller=${encodeURIComponent(sel.value)}` : "";
    const res = await fetch(`/api/status${q}`);
    const s = await res.json();
    if (epoch !== robotEpoch) return;
    state.status = s;
    state.config = s.config;
    // On first load the robot is already chosen server-side, so selectRobot()
    // never runs and #cockpit-target-select keeps its hardcoded pico2 default --
    // Start 1-Click would then run the wrong controller against the plugged
    // board (a CP2102 ESP32 is not reliably told apart from an RP2 by VID:PID,
    // so the MCU guard cannot always catch it, and the mismatch only surfaces at
    // flash time). Sync the Operations select to the active robot's controller
    // ONCE, then leave it alone so a deliberate later override still stands.
    if (!state._ctrlSelSynced) {
      const bcName = s.config && s.config.base_controller && s.config.base_controller.name;
      const tsel = document.getElementById("cockpit-target-select");
      // A controller with no entry of its own (a design's: gendrv) is shown by its silicon
      // (esp32), and controllerForRun sends the robot's own name back. Matching the name
      // alone left a reloaded page on the hardcoded pico2, and Start 1-Click sent that.
      if (bcName) learnBoardSilicon(bcName, s.config.base_controller.mcu);
      const want = controllerOption(tsel, bcName);
      if (tsel && want) {
        state._ctrlSelSynced = true;
        if (!loadedControllerName) loadedControllerName = bcName;
        if (tsel.value !== want) {
          tsel.value = want;
          if (window.__syncControllerSelects) window.__syncControllerSelects(want, "cockpit-target-select");
          // A programmatic set fires no "change": the DAC note follows by hand.
          if (typeof applyDacAvailability === "function") applyDacAvailability();
          logLine(`[console] base controller -> ${bcName} (synced to the active robot)`);
        }
      }
    }
    applyLaserConfigToPanel();
    syncStackButtons(s);
    state.mainBusy = s.main_busy;
    state.agentBusy = s.agent_busy_console;

    const distroSel = document.getElementById("hdr-distro-select");
    if (distroSel && s.ros_distro && document.activeElement !== distroSel) {
      distroSel.value = s.ros_distro;
    }

    // Robot name + branch header (don't clobber a field the user is editing)
    if (s.robot_name) state.robot_name = s.robot_name;
    if (Array.isArray(s.robots)) state.robots = s.robots;
    if (Array.isArray(s.designs)) state.designs = s.designs;
    if (typeof s.git_branch === "string") state.git_branch = s.git_branch;
    const robotInput = document.getElementById("hdr-robot-name");
    if (robotInput && document.activeElement !== robotInput) {
      robotInput.value = state.robot_name;
    }
    if (typeof updateBoardOnlyButtons === "function") updateBoardOnlyButtons();
    const branchInput = document.getElementById("hdr-git-branch");
    if (branchInput && document.activeElement !== branchInput) {
      branchInput.value = state.git_branch;
    }
    if (s.git) {
      const gvText = document.getElementById("git-version-text");
      const gvBadge = document.getElementById("git-version-badge");
      const ver = [s.git.version_at_start, s.git.version, s.git.commit].find(knownGit);
      if (!ver) hideGitChips();
      if (gvText && ver) gvText.textContent = ver;
      if (gvBadge) {
        if (s.git.dirty || s.git.moved_since_start) gvBadge.classList.add("is-dirty");
        else gvBadge.classList.remove("is-dirty");
      }
    }
    const cfgDistroSel = document.getElementById("cfg-ros-distro");
    if (cfgDistroSel && s.ros_distro) {
      cfgDistroSel.value = s.ros_distro;
    }

    updateMcuDiscoveryCard(s);
    if (s.detected_mcu || s.controller) {
      const detectedMcu = s.detected_mcu || s.controller;


      // The bus contradicting the config, said before the user presses Start
      // rather than twenty seconds into a run. The verdict is computed server
      // side from the one vid/pid table, so it cannot disagree with the guard
      // that refuses the flash.
      const mmEl = document.getElementById("hdr-mcu-mismatch");
      if (mmEl) {
        const mm = s.mcu_mismatch;
        if (mm) {
          mmEl.innerHTML = `⚠️ <b>Board does not match this robot.</b> ` +
            `<code>${escapeHtml(mm.controller)}</code> builds for <b>${escapeHtml(mm.expected)}</b>, ` +
            `but the board on the bus is <b>${escapeHtml(mm.detected)}</b> (${escapeHtml(mm.chip)}). ` +
            `Editing this design is fine; Flash and 1-Click are blocked until the ` +
            `board it is written for is plugged in.`;
          mmEl.hidden = false;
        } else {
          mmEl.hidden = true;
        }
      }
      noBoardSwitch(s);
      if (!window.hasInitializedPresets && typeof updateReferenceDesigns === "function") {
        window.hasInitializedPresets = true;
        updateReferenceDesigns(detectedMcu);
      }
    }

    if (s.sim_mode_active !== undefined && !window.hasSyncedSimMode) {
      window.hasSyncedSimMode = true;
      if (typeof updateSimModeUI === "function") {
        updateSimModeUI(robotRunMode() === "sim");
      }
    }
    if (typeof updateBringupSummary === "function") {
      updateBringupSummary();
    }

    const wsPill = document.getElementById("hdr-workspace-pill");
    if (wsPill) {
      wsPill.textContent = s.workspace_built ? "built" : "unbuilt";
      wsPill.className = "pill " + (s.workspace_built ? "pill-ok" : "pill-unknown");
    }
    // `hdr-workspace-pill` above already says built/unbuilt, and it is the
    // element the header actually has. A second readout of the same flag can
    // only ever agree with it or be a bug.

    // Both pills carry `pill-unknown` in the markup until the first poll lands;
    // setting only textContent left them grey forever, which read as "the
    // header never updates".
    const liveWhere = (s.liveness && s.liveness.where) || "host";
    const agentPill = document.getElementById("hdr-agent-pill");
    const agentAlive = s.agent_alive_external || s.agent_busy_console;
    if (agentPill) {
      agentPill.textContent = agentAlive ? "running" : "down";
      agentPill.className = "pill " + (agentAlive ? "pill-ok" : "pill-off");
      agentPill.title = agentAlive
        ? `micro-ROS agent detected on ${liveWhere}` + ((s.liveness && s.liveness.detail) ? `: ${s.liveness.detail}` : "")
        : `No micro-ROS agent process or container found on ${liveWhere}`;
    }
    const btnAgentStop = document.getElementById("btn-agent-stop");
    if (btnAgentStop) btnAgentStop.disabled = !s.agent_busy_console;

    const bringupPill = document.getElementById("hdr-bringup-pill");
    const bringupAlive = s.bringup_alive_external || s.bringup_busy_console;
    if (bringupPill) {
      bringupPill.textContent = bringupAlive ? "running" : "down";
      bringupPill.className = "pill " + (bringupAlive ? "pill-ok" : "pill-off");
      bringupPill.title = bringupAlive
        ? `Bringup nodes detected on ${liveWhere}`
        : `No bringup.launch.py / ekf_node / robot_state_publisher on ${liveWhere}`;
    }
    if (s.syslog) {
      updateSyslogUIState(s.syslog);
    }
    const bringupStartBtn = document.getElementById("btn-bringup-start");
    const bringupStopBtn = document.getElementById("btn-bringup-stop");
    if (bringupStartBtn) bringupStartBtn.disabled = s.bringup_busy_console;
    if (bringupStopBtn) bringupStopBtn.disabled = !s.bringup_busy_console;

    const autoBringupCfg = document.getElementById("cfg-auto-bringup");
    const autoBringupToggle = document.getElementById("bringup-auto-toggle");
    if (s.config && typeof s.config.auto_bringup === "boolean") {
      if (autoBringupCfg) autoBringupCfg.checked = s.config.auto_bringup;
      if (autoBringupToggle) autoBringupToggle.checked = s.config.auto_bringup;
    }

    if (!document.getElementById("install-workspace").value) {
      document.getElementById("install-workspace").value = s.workspace_path;
    }
    if (!document.getElementById("cfg-workspace").value) {
      document.getElementById("cfg-workspace").value = s.workspace_path;
    }
    if (s.config) {
      const c = s.config;
      const setIfEmpty = (id, val) => {
        const el = document.getElementById(id);
        if (el && !el.value) el.value = val;
      };
      document.getElementById("cfg-agent-transport").value = c.agent_transport;
      setIfEmpty("cfg-agent-device", c.agent_device);
      setIfEmpty("cfg-agent-port", c.agent_port);
      setIfEmpty("cfg-agent-baud", c.agent_baud);

      if (c.install_mode) {
        const hdrM = document.getElementById("hdr-install-mode");
        const tabM = document.getElementById("install-mode");
        if (hdrM && !localStorage.getItem("linorobot2_install_mode")) hdrM.value = c.install_mode;
        if (tabM && !localStorage.getItem("linorobot2_install_mode")) {
          tabM.value = c.install_mode;
          const isNative = c.install_mode === "native";
          const natCards = document.getElementById("install-native-cards");
          const dkrCard = document.getElementById("install-docker-card");
          if (natCards) natCards.style.display = isNative ? "block" : "none";
          if (dkrCard) dkrCard.style.display = isNative ? "none" : "block";
        }
      }

      if (c.agent_engine) {
        const hdrA = document.getElementById("hdr-agent-engine");
        const cfgA = document.getElementById("cfg-agent-engine");
        if (hdrA && !localStorage.getItem("linorobot2_agent_engine")) hdrA.value = c.agent_engine;
        if (cfgA && !localStorage.getItem("linorobot2_agent_engine")) cfgA.value = c.agent_engine;
      }

      if (c.container_registry) {
        const hdrR = document.getElementById("hdr-container-registry");
        const cfgR = document.getElementById("cfg-container-registry");
        const regMode = (c.container_registry === "custom" || (!["auto", "cluster", "dockerhub"].includes(c.container_registry))) ? "custom" : c.container_registry;
        const customVal = c.custom_registry || (!["auto", "cluster", "dockerhub"].includes(c.container_registry) ? c.container_registry : "");
        if (hdrR && !localStorage.getItem("linorobot2_container_registry")) hdrR.value = regMode;
        if (cfgR && !localStorage.getItem("linorobot2_container_registry")) cfgR.value = regMode;
        const hdrCust = document.getElementById("hdr-custom-registry");
        const cfgCust = document.getElementById("cfg-custom-registry");
        if (hdrCust) {
          if (!localStorage.getItem("linorobot2_custom_registry")) hdrCust.value = customVal;
          hdrCust.style.display = (regMode === "custom") ? "inline-block" : "none";
        }
        if (cfgCust) {
          if (!localStorage.getItem("linorobot2_custom_registry")) cfgCust.value = customVal;
          cfgCust.style.display = (regMode === "custom") ? "block" : "none";
        }
      }
    }
  } catch (e) {
    // server not reachable yet / transient -- ignore, next poll will retry
  }
}
setInterval(refreshStatus, 4000);
refreshStatus();

// ---------- Robot Name + Branch header ----------
// <robot>_config.yaml is the single source of truth; it is git
// auto-committed on the active branch before every action (server-side).
async function loadGitInfo() {
  try {
    const gi = await fetch("/api/gitinfo", { cache: "no-cache" }).then((r) => r.json());
    state.git_branch = gi.branch || state.git_branch;
    state.git_branches = gi.branches || [];
    const branchInput = document.getElementById("hdr-git-branch");
    if (branchInput && knownGit(state.git_branch) && document.activeElement !== branchInput) branchInput.value = state.git_branch;
    const text = document.getElementById("git-version-text");
    const badge = document.getElementById("git-version-badge");
    const shown = [gi.version_at_start, gi.version, gi.commit].find(knownGit);
    if (!shown || !knownGit(state.git_branch)) hideGitChips();
    if (text && shown) {
      text.textContent = shown;
    }
    const buildVerEl = document.getElementById("header-build-version");
    const aboutVerEl = document.getElementById("about-build-version");
    const buildVer = gi.build_version || shown;
    if (buildVer) {
      if (buildVerEl) buildVerEl.textContent = buildVersionText(buildVer);
      // The About modal used to hardcode an rc-... that never updated (Sim MCU walkthrough,
      // 2026-12-21): release verification read the stale string. It reads the same source
      // as the header badge -- /ws/VERSION through /api/gitinfo.
      if (aboutVerEl) aboutVerEl.textContent = buildVersionText(buildVer);
    }
    if (badge) {
      if (gi.dirty || gi.moved_since_start) badge.classList.add("is-dirty");
      else badge.classList.remove("is-dirty");
    }
  } catch (e) { /* ignore */ }
}

async function loadRobotList() {
  // A reply begun before a newer robot change (a selection, a design applied) is stale: dropped,
  // or it re-enabled Sim on a robot just built from a design (found by the walkthrough).
  const epoch = robotEpoch;
  try {
    const r = await fetch("/api/robots").then((x) => x.json());
    if (epoch !== robotEpoch) return;
    state.robots = r.robots || [];
    if (Array.isArray(r.designs)) state.designs = r.designs;
    state.robot_name = r.active || state.robot_name;
    state.reference = r.reference || state.reference || [];
    syncSimForDesign();
    if (typeof updateReferenceDesigns === "function") updateReferenceDesigns(loadedControllerName);
    if (typeof refreshSaveState === "function") refreshSaveState();
  } catch (e) { /* ignore */ }
}

// A reference design is a real robot and simulates nothing (user, 2026-10-06: "a ref design
// mean real robot, so no sim devices"): Sim mode and the Sim MCU are not offered for one,
// and a mode select left on Sim moves to Real. The pipeline refuses them too
// ([SIM REFUSED]); this says so before anyone presses Start.
function isReferenceDesign(name) {
  return (state.reference || []).includes(String(name || ""));
}
// What kind of robot is active (/api/robots `kind`): design | generated | real | sim. A robot
// is REAL when it is a design or was built from one (robot.reference): it simulates nothing
// and its actions need its board. A `sim` robot is the user's, with no design: a bare module.
function activeRobot() {
  return (state.robots || []).find((r) => r.name === state.robot_name) || null;
}
function activeRobotIsReal() {
  const r = activeRobot();
  return r ? !!r.real : isReferenceDesign(state.robot_name);
}
// What the robot runs as. Not a choice any more (user, 2026-10-06): a bare module simulates
// everything, and a real robot -- built from a design, or with any pin assigned -- simulates
// nothing. 1-Click and Bringup send this; the header shows it.
function robotRunMode() {
  return activeRobotIsReal() ? "real" : "sim";
}
// The Sim MCU robot itself: bare_sim, or the user's own sim robot renamed from it. Not
// the literal name -- a renamed sim robot is still sim (run-mode 🧪 Simulation, controller
// `sim`), and the no-board banner used to call one "a real robot" while its 1-Click ran
// and passed in sim (Sim MCU walkthrough, 2026-12-21).
function isSimMcuRobot(s) {
  if (activeRobotIsReal()) return false;
  const st = s || state.status || {};
  const bc = (st.config || {}).base_controller || {};
  return state.robot_name === "bare_sim" || String(bc.name || "").toLowerCase() === "sim";
}
function syncSimForDesign() {
  const real = activeRobotIsReal();
  const badge = document.getElementById("hdr-run-mode");
  if (badge) {
    badge.textContent = real ? "🔧 Real" : "🧪 Simulation";
    badge.classList.toggle("real", real);
    badge.classList.toggle("sim", !real);
    badge.title = real
      ? "A real robot: built from a reference design, or it has pins assigned. It simulates nothing and needs its own board."
      : "A bare module: no pin assigned but the LED, every device simulated. Pick a reference design or assign a pin to make it real.";
  }
  // A bare module is made real by a design or a pin; a real robot can go back to one.
  const makeReal = document.getElementById("btn-toggle-sim-mode");
  if (makeReal) makeReal.hidden = real;
  for (const id of ["btn-revert-bare", "btn-revert-bare-pins"]) {
    const b = document.getElementById(id);
    if (b) b.hidden = !real;
  }
  // The Sim MCU is a board-less SIMULATION: not offered to a real robot.
  for (const id of ["cfg-mcu", "cockpit-target-select", "hw-flash-env"]) {
    const opt = [...(document.getElementById(id)?.options || [])].find((o) => o.value === "sim");
    if (opt) opt.disabled = real;
  }
  if (typeof updateSimModeUI === "function") updateSimModeUI(!real);
  if (typeof window !== "undefined" && window.__updateSimWorld) window.__updateSimWorld();
}

// Dropdown picker shared by the Robot and Branch header fields. Ported from
// robot_config_engine's tested initBranchPicker(): the input itself opens the
// list, ArrowUp/Down opens it, Escape closes it, typing filters it live, and
// the entry matching the current value carries a green dot.
function initHeaderPicker({ inputId, caretId, menuId, loadItems, onPick, emptyText }) {
  const input = document.getElementById(inputId);
  const caret = document.getElementById(caretId);
  const menu = document.getElementById(menuId);
  if (!input || !menu) return;

  const close = () => {
    menu.hidden = true;
    if (caret) caret.setAttribute("aria-expanded", "false");
  };

  const pick = (name) => {
    input.value = name;
    close();
    onPick(name);
  };

  const render = (res) => {
    const items = (res && Array.isArray(res.items)) ? res.items : (Array.isArray(res) ? res : []);
    const current = res && res.current;
    if (!items.length) {
      menu.innerHTML = `<div class="branch-empty">${escapeHtml(emptyText)}</div>`;
      return;
    }
    const typed = input.value.trim();
    menu.innerHTML = items.map((b) => `
      <button type="button" role="option" class="branch-item${b === current ? " is-current" : ""}${b === typed ? " is-active" : ""}" data-name="${escapeHtml(b)}">
        <span class="branch-cur-dot"></span><span>${escapeHtml(b)}</span>${
          b === current ? '<span style="margin-left:auto;font-size:0.68rem;opacity:0.6">current</span>' : ""
        }
      </button>`).join("");
    menu.querySelectorAll(".branch-item").forEach((btn) => {
      btn.addEventListener("click", () => pick(btn.dataset.name));
    });
  };

  const open = async () => {
    menu.hidden = false;
    if (caret) caret.setAttribute("aria-expanded", "true");
    menu.innerHTML = `<div class="branch-empty">Loading…</div>`;
    try {
      const res = await loadItems();
      render(res);
    } catch (err) {
      console.error("[initHeaderPicker] Error loading items:", err);
      menu.innerHTML = `<div class="branch-empty">Failed to load items.</div>`;
    }
  };

  input.addEventListener("click", (e) => { e.stopPropagation(); if (menu.hidden) open(); });
  input.addEventListener("keydown", (e) => {
    if ((e.key === "ArrowDown" || e.key === "ArrowUp") && menu.hidden) { e.preventDefault(); open(); }
  });
  if (caret) {
    caret.addEventListener("click", (e) => {
      e.stopPropagation();
      if (menu.hidden) open(); else close();
    });
  }
  // Re-filter the visible list as the user types.
  input.addEventListener("input", () => {
    if (menu.hidden) return;
    const typed = input.value.trim().toLowerCase();
    menu.querySelectorAll(".branch-item").forEach((btn) => {
      btn.style.display = btn.dataset.name.toLowerCase().includes(typed) ? "" : "none";
      btn.classList.toggle("is-active", btn.dataset.name === input.value.trim());
    });
  });
  document.addEventListener("click", (e) => {
    if (!menu.hidden && !menu.contains(e.target) && e.target !== input && e.target !== caret) close();
  });
  document.addEventListener("keydown", (e) => {
    if (e.key === "Escape" && !menu.hidden) { close(); input.blur(); }
  });
}

// A robot's name: the backend's one rule (cockpit_paths.ROBOT_NAME_PATTERN), which the header
// field's `pattern` repeats. A hyphen is legal (rover-unoq: the firmware's node name maps it to
// "_"); a stricter copy here and in the field left such a robot unselectable, or marked invalid
// while selected (2026-10-15, 2026-10-16).
const ROBOT_NAME_RE = /^[A-Za-z0-9][A-Za-z0-9_.-]{0,63}$/;

// byUser: the header's robot selector. A robot the user picks is a choice the
// no-board switch must respect, exactly like a controller pick -- otherwise
// choosing pico2_mecanum with nothing plugged in was undone by the next poll.
async function selectRobot(name, byUser = true) {
  name = (name || "").trim();
  if (!name || !ROBOT_NAME_RE.test(name)) {
    logLine(`[console] invalid robot name: "${name}" (letters, digits, _, - or ., starting with a letter or digit)`);
    const ri = document.getElementById("hdr-robot-name");
    if (ri) ri.value = state.robot_name;
    return;
  }
  if (name === state.robot_name) return;
  // The tool holds a robot's board out of micro-ROS (app-tool.js): switching the header to
  // another robot left STOP, Back to robot and the bring-up steps aimed at a robot nobody
  // could see. Leave the tool first.
  if (typeof tool !== "undefined" && tool.open) {
    const held = tool.robot || state.robot_name;
    logLine(`[console] robot not switched: the tool is open for ${held}. Press Back to robot on Hardware Tests first.`);
    if (typeof showActionBanner === "function") {
      showActionBanner("Leave the tool first.",
        `The tool is open for ${held}: press Back to robot on Hardware Tests, then switch robots.`);
    }
    const ri = document.getElementById("hdr-robot-name");
    if (ri) ri.value = state.robot_name;
    return;
  }
  if (byUser) userChoseController = true;   // a real change of robot, by the user
  // Autosave (app-hardware.js): the robot being left keeps its last edits, and a NEW name is
  // created from what is on screen.
  const wasNew = !(state.robots || []).some((r) => r.name === name || r.select === name);
  if (typeof flushAutosave === "function" && typeof robotIsNamed === "function" && robotIsNamed()) {
    await flushAutosave();
  }
  try {
    robotEpoch++;
    const res = await fetch("/api/robot/select", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ name }),
    }).then((r) => r.json());
    robotEpoch++;
    if (res.error || res.detail) {
      logLine(`[console] ${res.error || res.detail}`);
      const ri = document.getElementById("hdr-robot-name");
      if (ri) ri.value = state.robot_name;
      return;
    }
    state.robot_name = res.active || res.robot_name || name;
    // The robot's controller switches WITH its name: the awaits below let a status poll in, and
    // noBoardSwitch() then saw the new robot beside the previous robot's controller, judged it a
    // bare module on the wrong silicon and rebuilt it as one (2026-10-18: a udp4 robot on domain
    // 43 came back serial on domain 0).
    const bcNow = ((res.config || {}).base_controller || {}).name;
    if (bcNow) loadedControllerName = bcNow;
    state.robots = res.robots || [];
    // The status names the active config; until the next poll it is the robot just left.
    if (res.robot_config_path) state.status = Object.assign({}, state.status || {}, { robot_config_path: res.robot_config_path });
    if (typeof autosaveAfterNaming === "function") await autosaveAfterNaming(wasNew);
    state.config = res.config || state.config;
    // Push the switched robot's workflow settings into the header selects.
    const c = state.config || {};
    const put = (id, v) => { const el = document.getElementById(id); if (el && v != null) el.value = v; };
    put("hdr-distro-select", c.ros_distro);
    put("hdr-install-mode", c.install_mode);
    put("hdr-agent-engine", c.agent_engine);
    put("install-mode", c.install_mode);
    put("cfg-agent-engine", c.agent_engine);
    put("hdr-container-registry", c.container_registry);
    put("cfg-container-registry", c.container_registry);
    const ri = document.getElementById("hdr-robot-name");
    if (ri) ri.value = state.robot_name;
    syncSimForDesign();

    // The base controller has to follow the robot, or the two silently diverge.
    // 1-Click reads its controller from #cockpit-target-select, NOT from the
    // robot selector, so leaving this stale means switching robots and pressing
    // Start runs the PREVIOUS robot's controller -- against the previous
    // robot's port, with no warning anywhere in the UI. That is the §3 single
    // source of truth inverted: the config file is the selection, so the select
    // must reflect it. Only adopt a value the select actually offers; assigning
    // an unknown one blanks the element and is worse than leaving it alone.
    // The selects list silicon; a config may name its board (gendrv -> esp32).
    const bcBoard = (c.base_controller || {}).name;
    learnBoardSilicon(bcBoard, (c.base_controller || {}).mcu);
    const bcName = bcBoard ? siliconOf(bcBoard) : bcBoard;
    if (bcBoard) loadedControllerName = bcBoard;
    const tsel = document.getElementById("cockpit-target-select");
    const want = controllerOption(tsel, bcName);
    if (tsel && bcName) {
      if (want) {
        if (tsel.value !== want) {
          tsel.value = want;
          syntheticControllerChange = true;
          try { tsel.dispatchEvent(new Event("change")); } finally { syntheticControllerChange = false; }
          logLine(`[console] base controller -> ${bcBoard}`);
        }
        if (window.__syncControllerSelects) window.__syncControllerSelects(want, "cockpit-target-select");
      } else {
        logLine(`[console] warning: no '${bcName}' entry in the base-controller list; 1-Click will use '${tsel.value}'`);
      }
    }

    logLine(`[console] active robot -> ${state.robot_name}  (${res.robot_config_path || "<robot>_config.yaml"})`);
    // Tabs 1-4 and the Settings YAML editor show the robot that is now active. They kept
    // the previous one's fields, so a Save after switching robots wrote them into the new robot.
    if (typeof loadHardwareConfig === "function") await loadHardwareConfig();
    if (typeof loadRobotConfig === "function") await loadRobotConfig();
    refreshStatus();
  } catch (e) {
    logLine(`[console] robot select failed: ${e}`);
  }
}

function checkoutBranch(branch) {
  branch = (branch || "").trim();
  if (!branch || !/^[A-Za-z0-9._/-]+$/.test(branch)) {
    logLine(`[console] invalid branch name: "${branch}"`);
    return;
  }
  if (branch === state.git_branch) {
    logLine(`[console] already on branch "${branch}"`);
    return;
  }
  setConsoleTitle(`git checkout ${branch}`);
  logLine(`$ git checkout ${branch}`);
  fetch("/api/gitinfo/branch", {
    method: "POST",
    headers: { "Content-Type": "application/json" },
    body: JSON.stringify({ branch }),
  }).then(async (response) => {
    if (!response.ok || !response.body) {
      logLine(`[console] checkout failed: HTTP ${response.status}`);
      return;
    }
    const reader = response.body.getReader();
    const decoder = new TextDecoder();
    let buf = "";
    for (;;) {
      const { done, value } = await reader.read();
      if (done) break;
      buf += decoder.decode(value, { stream: true });
      const parts = buf.split("\n\n");
      buf = parts.pop();
      for (const chunk of parts) {
        const m = /^data: (.*)$/m.exec(chunk);
        if (!m) continue;
        try {
          const payload = JSON.parse(m[1]);
          if (payload.line) logLine(payload.line);
          if (typeof payload.exit_code === "number") {
            logLine(`[console] checkout exited ${payload.exit_code}`);
            loadGitInfo();
            refreshStatus();
          }
        } catch (e) { /* ignore */ }
      }
    }
  }).catch((e) => logLine(`[console] checkout error: ${e}`));
}

function setupRobotBranchHeader() {
  const robotInput = document.getElementById("hdr-robot-name");
  const branchInput = document.getElementById("hdr-git-branch");
  const toNameBtn = document.getElementById("btn-branch-to-name");
  if (!robotInput || !branchInput) return;

  robotInput.addEventListener("keydown", (e) => {
    if (e.key === "Enter") { e.preventDefault(); robotInput.blur(); }
  });
  robotInput.addEventListener("blur", () => selectRobot(robotInput.value));

  branchInput.addEventListener("keydown", (e) => {
    if (e.key === "Enter") { e.preventDefault(); checkoutBranch(branchInput.value); }
  });

  initHeaderPicker({
    inputId: "hdr-robot-name",
    caretId: "btn-robot-menu",
    menuId: "robot-menu",
    emptyText: "No saved robot configs.",
    loadItems: async () => {
      await loadRobotList();
      // A robot is named by its file's CONTENT (robot.name), so two files can
      // claim one name. Every file still gets a row -- losing one to a name
      // clash is how a robot disappears from the cockpit while the CLI can
      // still see it -- and `select` is the handle that reaches THIS file: the
      // name when it is unique, the filename stem when it is not. The clash is
      // shown rather than resolved, because only the user can fix it.
      return {
        // The user's robots, plus the Sim MCU robot and whatever is active. Reference designs
        // are applied to a robot from the MCU & Sim tab, not switched to; generated bare
        // modules follow the board on their own (user, 2026-10-06).
        items: state.robots
          .filter((r) => r.active || r.name === "bare_sim" || (r.kind !== "design" && r.kind !== "generated"))
          .map((r) => (r.conflict ? `${r.name} (${r.filename})` : r.name)),
        current: state.robot_name,
      };
    },
    onPick: (label) => {
      const hit = state.robots.find(
        (r) => label === r.name || label === `${r.name} (${r.filename})`);
      return selectRobot(hit ? hit.select : label);
    },
  });

  initHeaderPicker({
    inputId: "hdr-git-branch",
    caretId: "btn-branch-menu",
    menuId: "branch-menu",
    emptyText: "No local git branches.",
    loadItems: async () => {
      await loadGitInfo();
      return { items: state.git_branches, current: state.git_branch };
    },
    onPick: checkoutBranch,
  });

  toNameBtn.addEventListener("click", async () => {
    const n = (robotInput.value || state.robot_name || "").trim();
    if (!n) return;
    if (n !== state.robot_name) {
      await selectRobot(n);
    }
    branchInput.value = n;
    checkoutBranch(n);
  });

  loadRobotList();
  loadGitInfo();
}
setupRobotBranchHeader();

// =============================================================================
// Header Git Version Badge — shows the 7-char commit the web server booted on;
// click to reveal the branch, remotes and last 10 commits (GET /api/gitinfo).
// =============================================================================
function initGitVersionBadge() {
  const badge = document.getElementById("git-version-badge");
  const text = document.getElementById("git-version-text");
  const popover = document.getElementById("git-version-popover");
  if (!badge || !text || !popover) return;

  const esc = (s) => String(s == null ? "" : s).replace(/[&<>"']/g, (c) => (
    { "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;", "'": "&#39;" }[c]
  ));

  let loaded = null;

  const render = (info) => {
    const remotes = (info.remotes || []).map((r) => `
      <div class="gv-line">
        <span class="gv-remote-name">${esc(r.name)}</span>
        <span class="gv-val">${esc(r.url)}</span>
      </div>`).join("") || `<div class="gv-line"><span class="gv-val">(no remotes)</span></div>`;

    const commits = (info.commits || []).map((c) => `
      <li>
        <div><span class="gv-hash">${esc(c.hash)}</span> <span class="gv-subject">${esc(c.subject)}</span></div>
        <div class="gv-meta">${esc(c.author)} · ${esc(c.date)} (${esc(c.reldate)})</div>
      </li>`).join("") || `<li><span class="gv-meta">(no commit history)</span></li>`;

    const movedNote = info.moved_since_start
      ? `<div class="gv-note">⚠ HEAD is now at <code>${esc(info.version)}</code> — the server is still running the <code>${esc(info.version_at_start)}</code> build. Restart server.py to pick up the new code.</div>`
      : "";
    const dirtyNote = info.dirty
      ? `<div class="gv-note">Working tree has uncommitted changes.</div>`
      : "";

    popover.innerHTML = `
      <h4>Version</h4>
      <div class="gv-line"><span class="gv-key">server @</span><span class="gv-val">${esc(info.version_at_start || info.version)}</span></div>
      <div class="gv-line"><span class="gv-key">branch</span><span class="gv-val">${esc(info.branch)}</span></div>
      <h4>Remotes</h4>
      ${remotes}
      <h4>Last 10 commits</h4>
      <ol class="gv-commits">${commits}</ol>
      ${movedNote}
      ${dirtyNote}`;
  };

  const load = async () => {
    try {
      const res = await fetch("/api/gitinfo", { cache: "no-cache" });
      if (!res.ok) return null;
      return await res.json();
    } catch (e) {
      return null;
    }
  };

  const closePopover = () => {
    popover.hidden = true;
    badge.setAttribute("aria-expanded", "false");
  };

  const openPopover = async () => {
    const fresh = await load();
    if (fresh) {
      loaded = fresh;
      render(loaded);
      const branchInput = document.getElementById("hdr-git-branch");
      if (branchInput && document.activeElement !== branchInput) {
        branchInput.value = fresh.branch;
      }
    }
    if (!loaded) return;
    popover.hidden = false;
    badge.setAttribute("aria-expanded", "true");
  };

  badge.addEventListener("click", (e) => {
    e.stopPropagation();
    if (popover.hidden) openPopover();
    else closePopover();
  });
  document.addEventListener("click", (e) => {
    if (!popover.hidden && !popover.contains(e.target) && e.target !== badge) closePopover();
  });
  document.addEventListener("keydown", (e) => {
    if (e.key === "Escape" && !popover.hidden) closePopover();
  });

  // Prime the badge label at startup.
  load().then((info) => {
    // A deployment that cannot know its git state (the Docker image carries
    // no .git) shows nothing rather than "unknown"/"no-git": a chip that can
    // only ever say "unknown" makes the chips that matter look unreliable.
    const version = info && [info.version_at_start, info.version, info.commit].find(knownGit);
    if (!info || !version) {
      hideGitChips();
      return;
    }
    loaded = info;
    render(info);
    text.textContent = version;
    if (info.dirty || info.moved_since_start) badge.classList.add("is-dirty");
    const branchInput = document.getElementById("hdr-git-branch");
    if (branchInput && !knownGit(info.branch)) {
      hideGitChips();
    } else if (branchInput && document.activeElement !== branchInput) {
      branchInput.value = info.branch;
    }
  });
}
initGitVersionBadge();



// No MCU board on the bus: warn, and switch the controller selects to the
// simulated MCU (the host firmware) so Start 1-Click and Bringup give a running
// robot instead of a flash error -- the same fallback the pipeline makes. Only
// on `board_on_bus === false`, which counts a board in BOOTSEL (no tty) as
// present, so a flash in progress is never switched away. A board that appears
// later switches the selects back to what was chosen before -- but only when
// the switch was ours; a Sim MCU the user picked stays picked.
let noBoardSwitchedFrom = null;
let userChoseController = false;
// Set ONLY by a hand pick in a controller select (not by choosing a robot): the user's own
// robot with no design follows the board unless the user picked its controller themselves.
let controllerPickedByHand = false;
// Set while selectRobot() re-fires "change" on the controller select to follow
// the robot it just loaded: that is not a user choice. (isTrusted cannot tell:
// automation and assistive tools fire untrusted events for real choices.)
let syntheticControllerChange = false;
// Any choice the user makes is final: someone who picks the Sim MCU (or picks
// it again after we switched) may want to try it before the board, so a board
// appearing later must not take it away. Programmatic sets fire no "change".
document.addEventListener("change", (e) => {
  if (!syntheticControllerChange && ["cfg-mcu", "cockpit-target-select", "hw-flash-env"].includes(e.target?.id)) {
    noBoardSwitchedFrom = null;
    userChoseController = true;
    controllerPickedByHand = true;
  }
});
// The Sim MCU is a robot of its own, bare_sim (every simulated device on,
// every pin -1), not the current robot relabelled -- so choosing it switches
// the active robot, and leaving it switches back to the robot you had.
let robotBeforeSim = null, robotBeforeSimSilicon = null;
async function useSimRobot() {
  if (state.robot_name === "bare_sim") return;
  robotBeforeSim = state.robot_name;
  robotBeforeSimSilicon = siliconOf(loadedControllerName);
  await selectRobot("bare_sim", false);
}
// Leaving the Sim MCU for a silicon: back to the robot you had if it is that
// silicon, else to that silicon's bare robot. A robot is one board, so a Pico 2
// design is never relabelled as an ESP32 (the reference design and the MCU
// must match).
async function leaveSimRobot(silicon) {
  if (state.robot_name !== "bare_sim") return;
  const back = robotBeforeSim && robotBeforeSim !== "bare_sim" && robotBeforeSimSilicon === silicon
    ? robotBeforeSim : `bare_${silicon}`;
  robotBeforeSim = robotBeforeSimSilicon = null;
  await selectRobot(back, false);
  const sel = document.getElementById("cfg-mcu");
  if (sel && silicon && sel.value !== silicon) {
    sel.value = silicon;
    if (window.__syncControllerSelects) window.__syncControllerSelects(silicon, "cfg-mcu");
  }
  if (typeof updateReferenceDesigns === "function") updateReferenceDesigns(silicon);
}
// A user's pick in any controller select.
document.addEventListener("change", (e) => {
  if (syntheticControllerChange || !["cfg-mcu", "cockpit-target-select", "hw-flash-env"].includes(e.target?.id)) return;
  if (e.target.value === "sim") useSimRobot();
  else leaveSimRobot(e.target.value);
});

// The default robot for a detected board: `lino_<mcu>` (lino_esp32, lino_unoq), the user's
// to rename. Not `rover_<mcu>`: older releases shipped rover_pico2 and its siblings, and a
// stale copy left in a config directory would be picked up as this robot. Created as a bare module of that board, every device simulated; an existing one
// (tuned, or built from a design since) is selected as it is.
async function useDefaultRobotFor(sil) {
  const name = `lino_${sil}`;
  if (state.robot_name === name) return;
  const existed = (state.robots || []).some((r) => r.name === name);
  await selectRobot(name, false);
  if (!existed && state.robot_name === name && typeof applyReferenceDesign === "function") {
    state.status = Object.assign({}, state.status || {}, { detected_mcu: sil, mcu_detected: true });
    await applyReferenceDesign(BARE_CHOICE, name);
  }
}

let noBoardBusy = false;
async function noBoardSwitch(s) {
  const el = document.getElementById("hdr-no-board");
  // A robot on Wi-Fi (udp4) is never on this bus: an empty bus is not "no board", so it is
  // neither swapped for the Sim MCU nor told it was (2026-10-16: a Wi-Fi robot read "switched
  // to the Sim MCU"). The Sim MCU's own udp4 is not Wi-Fi (/api/status leaves it out).
  const overTheAir = !!s.board_on_wifi;
  const absent = s.board_on_bus === false && !overTheAir;
  if (!noBoardBusy) {
    noBoardBusy = true;
    try {
      // Only a GENERATED robot (a bare module) may be swapped for the Sim MCU: a real robot --
      // any reference design, or one the user saved -- stays what the user chose (user,
      // 2026-10-06: "ref design are real robots, user can select it independent of detected mcu").
      if (absent && !userChoseController && state.robot_name && state.robot_name !== "bare_sim"
          && isGeneratedRobot(state.robot_name)) {
        noBoardSwitchedFrom = state.robot_name;
        await useSimRobot();
      } else if (!absent && s.mcu_detected && (noBoardSwitchedFrom || !userChoseController)
                 && isGeneratedRobot(state.robot_name)) {
        // A board is plugged and no robot of the user's is active: the default robot for it,
        // `lino_<mcu>` (user, 2026-10-06: "when mcu is detected, the default robot name has it
        // as suffix"), a bare module of that board, every device simulated (a UNO Q: its
        // STM32). Back from the Sim MCU to the robot it left when that is a robot of the user's
        // on this same silicon. Only once the bus NAMES the silicon: a board in BOOTSEL, or a
        // bridge with no tty yet, is on the bus before it can be classified.
        const sil = siliconOf(s.detected_mcu);
        const back = noBoardSwitchedFrom && !isGeneratedRobot(noBoardSwitchedFrom) &&
          robotBeforeSimSilicon === sil ? noBoardSwitchedFrom : null;
        noBoardSwitchedFrom = null;
        if (back) await selectRobot(back, false);
        else if (sil) await useDefaultRobotFor(sil);
      } else if (!absent && s.mcu_detected && !controllerPickedByHand && activeRobot()?.kind === "sim") {
        // The user's robot with no design IS a bare module of its board. A default-named one
        // (lino_esp32) gives way to the new board's own default robot; one the user renamed
        // becomes the new board's bare module, keeping its name. A robot built from a design
        // is real and never follows.
        // The robot's own controller, from the config this answer carries (the server's active
        // robot), not the page's copy, which trails a robot switch.
        const sil = siliconOf(s.detected_mcu);
        const bc = (s.config || {}).base_controller || {};
        const own = bc.mcu && bc.mcu !== "host" ? bc.mcu : siliconOf(bc.name || loadedControllerName);
        if (sil && sil !== own) {
          if (/^lino_[a-z0-9]+$/.test(state.robot_name)) await useDefaultRobotFor(sil);
          else if (typeof applyReferenceDesign === "function") {
            const was = state.robot_name;
            state.status = Object.assign({}, state.status || {}, { detected_mcu: s.detected_mcu, mcu_detected: true });
            await applyReferenceDesign(BARE_CHOICE, was);
          }
        }
      }
    } finally {
      noBoardBusy = false;
    }
  }
  if (!el) return;
  // Sim by MODE, not by name: a sim robot the user renamed is still the Sim MCU robot
  // (its 1-Click runs and passes in sim), and the banner used to call it "a real robot".
  const onSim = isSimMcuRobot(s);
  if (absent && !onSim) {
    // A board robot with nothing plugged in: say what will happen rather than overriding.
    el.innerHTML = isGeneratedRobot(state.robot_name)
      ? "⚠️ <b>No MCU board detected.</b> 1-Click will run the <b>Sim MCU</b> " +
        "(the firmware, running on this computer) until a board is plugged in."
      : `⚠️ <b>No MCU board detected.</b> <code>${escapeHtml(state.robot_name)}</code> is a real robot: ` +
        "you can edit it freely, but Flash, 1-Click and Bringup need its board. " +
        "Pick the <b>Sim MCU</b> robot (<code>bare_sim</code>) to try the stack without hardware.";
    el.hidden = false;
  } else if (absent && onSim) {
    el.innerHTML = `⚠️ <b>No MCU board detected</b> — ${noBoardSwitchedFrom ? "switched to" : "this is"} ` +
      `the <b>Sim MCU</b> robot (<code>${escapeHtml(state.robot_name)}</code>: the firmware running on this ` +
      "computer over micro-ROS, every simulated device, no pins), so 1-Click and Bringup work with nothing " +
      "plugged in. Plug a board in to flash and run it" +
      (noBoardSwitchedFrom ? ` (the robot then follows that board: <code>${escapeHtml(noBoardSwitchedFrom)}</code> ` +
        `if it is the same MCU, otherwise that MCU's bare robot)` : "") + ".";
    el.hidden = false;
  } else {
    el.hidden = true;
  }
}
