// Mecanum X-pattern note: a small floating reminder for beginners, shown
// whenever the active robot's kinematics base type (#cfg-kinematics, the Base
// tab's drive-mechanism select) is "mecanum". It hides for 2wd/4wd, is
// dismissed by its close button, and re-appears when the base type changes --
// so switching away to another drive and back to mecanum shows it again, and
// switching to another mecanum robot shows it for that robot. A dismissal is
// per session and per continuous mecanum selection: it never survives a reload.
// The note lives in index.html (#mecanum-x-note) and is styled in style.css;
// it floats bottom-right above the output dock and never takes focus.
(function () {
  "use strict";

  const NOTE_ID = "mecanum-x-note";
  // The selection the close button dismissed for: "<robot>|mecanum".
  let dismissedKey = null;
  // The base type seen at the last check, to re-arm on any change.
  let lastBase = null;

  function baseType() {
    const el = document.getElementById("cfg-kinematics");
    return el ? el.value : "";
  }

  function robotName() {
    return (typeof state !== "undefined" && state && state.robot_name) || "";
  }

  function selectionKey() {
    return robotName() + "|" + baseType();
  }

  function refresh() {
    const note = document.getElementById(NOTE_ID);
    if (!note) return;
    const base = baseType();
    // Any change of the base type re-arms the note: a dismissal only lasts
    // while that same mecanum selection stays on screen.
    if (base !== lastBase) {
      lastBase = base;
      dismissedKey = null;
    }
    note.hidden = !(base === "mecanum" && dismissedKey !== selectionKey());
  }

  function init() {
    const note = document.getElementById(NOTE_ID);
    if (!note) return;
    note.querySelector(".mecanum-note-close")?.addEventListener("click", () => {
      dismissedKey = selectionKey();
      refresh();
    });
    // The user's own pick fires "change"; the base type also moves without one
    // (a robot switch fills the select programmatically), so check once a second.
    document.getElementById("cfg-kinematics")?.addEventListener("change", refresh);
    refresh();
    setInterval(refresh, 1000);
  }

  if (document.readyState === "loading") {
    document.addEventListener("DOMContentLoaded", init);
  } else {
    init();
  }
})();
