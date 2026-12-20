"use strict";
// ms-xy1.0: built-in driving models only (Scarab / K-model Nav / CD210); no eGPU or Jetson.
const EN = {
  title: "Driving models", internal: "Driving model",
  internal_help: "Restart comma to apply. Scarab and K-model Nav compile on first use.",
  internal_saved: "Saved. Restart comma to apply.", failed: "Internal model failed to start. Using CD210.",
  change: "Change model", close: "Close", current: "This boot", noo: "NOO supported",
};
const API = "/api/model/library";
let lastLibrary = null;
let initialized = false;

function t(key) { return typeof getUIText === "function" ? getUIText(`model_library_${key}`, EN[key]) : EN[key]; }
function text(tag, value) { const e = document.createElement(tag); e.textContent = value; return e; }

async function selectInternal(model) {
  try {
    const response = await postJson(API, { action: "select_internal", model });
    renderLibrary(response.library, true);
    if (typeof showAppToast === "function") showAppToast(t("internal_saved"));
    return true;
  } catch (error) {
    if (typeof showAppToast === "function") showAppToast(error?.message || String(error), { tone: "error" });
    return false;
  }
}

export function renderLibrary(library, force = false) {
  if (!library?.internal_models) return;
  const root = document.getElementById("externalModelLibrary");
  if (!root) return;
  lastLibrary = library;
  root.hidden = false;
  const dialog = document.getElementById("modelLibraryDialog");
  const editor = document.getElementById("modelLibraryEditor");
  // Keep the submitted choice stable until its response arrives.
  if (!force && (editor.dataset.saving || editor.querySelector("select")?.disabled)) return;
  const internal = library.internal_models;
  const current = library.internal || internal[library.internal_effective] || "CD210";
  const next = internal[library.internal_selected] || current;
  if (!root.querySelector("button")) {
    const summary = text("div", "");
    summary.className = "model-library__summary";
    summary.append(text("strong", ""), text("p", ""));
    const button = text("button", "");
    button.id = "btnChangeModel";
    button.type = "button";
    button.className = "btn";
    button.setAttribute("aria-haspopup", "dialog");
    button.setAttribute("aria-controls", "modelLibraryDialog");
    button.addEventListener("click", () => { dialog.showModal(); refresh(); });
    root.append(summary, button);
    document.getElementById("btnCloseModelLibrary").addEventListener("click", () => dialog.close());
  }
  root.querySelector("strong").textContent = next;
  root.querySelector("p").textContent = [`${t("internal")} ${current}${next !== current ? " → " + next : ""}`,
    library.internal_failed && t("failed")].filter(Boolean).join(" · ");
  root.querySelector("button").textContent = t("change");
  document.getElementById("modelLibraryTitle").textContent = t("title");
  document.getElementById("btnCloseModelLibrary").textContent = t("close");
  const signature = JSON.stringify([internal, library.internal_noo, current, next, library.internal_selected, library.internal_failed, t("title")]);
  if (!force && editor.dataset.signature === signature) return;
  editor.dataset.signature = signature;
  const label = text("label", t("internal"));
  const choice = document.createElement("select");
  choice.setAttribute("aria-label", t("internal"));
  for (const [id, name] of Object.entries(internal)) {
    const option = text("option", library.internal_noo?.includes(id) ? `${name} · ${t("noo")}` : name);
    option.value = id;
    choice.append(option);
  }
  choice.value = library.internal_selected;
  choice.addEventListener("change", async () => {
    editor.dataset.saving = "1";
    choice.disabled = true;
    try {
      if (!await selectInternal(choice.value)) renderLibrary(library, true);
    } finally {
      delete editor.dataset.saving;
      choice.disabled = false;
    }
  });
  label.append(choice);
  editor.replaceChildren(label, text("p", `${t("current")} ${current} · ${t("internal_help")}`));
  if (library.internal_failed) editor.append(text("p", t("failed")));
  else if (next !== current) editor.append(text("p", t("internal_saved")));
}

export async function refresh() {
  try {
    renderLibrary((await getJson(API))?.library);
  } catch (_error) {
    // Keep the last rendered choice; the next refresh retries.
  }
}

function init() {
  if (initialized) return;
  initialized = true;
  refresh();
}

function render() {
  if (lastLibrary) renderLibrary(lastLibrary, true);
}

const CarrotModelLibrary = Object.freeze({ init, refresh, render });
globalThis.CarrotModelLibrary = CarrotModelLibrary;

export { CarrotModelLibrary };
