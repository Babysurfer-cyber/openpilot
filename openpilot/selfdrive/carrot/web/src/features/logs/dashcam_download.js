const KST_OFFSET_SECONDS = 9 * 60 * 60;
const DOWNLOAD_KINDS = [
  ["road", "dashcam_download_road", "Front video (fcamera)"],
  ["wide", "dashcam_download_wide", "Wide video (ecamera)"],
  ["qcamera", "dashcam_download_qcamera", "Standard video (qcamera)"],
  ["rlog", "dashcam_download_rlog", "Full log (rlog)"],
];
const SELECTED_DOWNLOAD_KINDS = [
  ...DOWNLOAD_KINDS,
  ["qlog", "dashcam_download_qlog", "Small log (qlog)"],
  ["driver", "dashcam_download_driver", "Driver video (dcamera)"],
];
const SELECTED_DOWNLOAD_DEFAULTS = new Set(["qcamera", "rlog"]);

export function dashcamDownloadFields(epochSeconds) {
  const local = new Date((epochSeconds + KST_OFFSET_SECONDS) * 1000).toISOString();
  return { date: local.slice(0, 10), time: local.slice(11, 19) };
}

export function dashcamDownloadBounds(ranges) {
  let startEpoch = Infinity;
  let endEpoch = 0;
  for (const range of ranges) {
    if (!(range?.startEpoch > 0 && range.endEpoch > range.startEpoch)) continue;
    startEpoch = Math.min(startEpoch, range.startEpoch);
    endEpoch = Math.max(endEpoch, range.endEpoch);
  }
  return endEpoch ? { startEpoch, endEpoch } : null;
}

function dateTimeLabel(epochSeconds) {
  const { date, time } = dashcamDownloadFields(epochSeconds);
  return `${date} ${time}`;
}

function rangeLabels(ranges) {
  return ranges.map(({ startEpoch, endEpoch }) => `${dateTimeLabel(startEpoch)} – ${dateTimeLabel(endEpoch)}`).join("\n");
}

function sizeLabel(bytes) {
  return bytes >= 1024 ** 3 ? `${(bytes / 1024 ** 3).toFixed(1)} GB` : `${(bytes / 1024 ** 2).toFixed(1)} MB`;
}

// "0-5,9": a whole drive of picked segments still fits in a download link.
export function dashcamSegmentNumbers(segments) {
  const numbers = [...new Set(segments.map((name) => Number(name.slice(name.lastIndexOf("--") + 2))))]
    .sort((a, b) => a - b);
  const ranges = [];
  for (const number of numbers) {
    const last = ranges.at(-1);
    if (last && number === last[1] + 1) last[1] = number;
    else ranges.push([number, number]);
  }
  return ranges.map(([first, last]) => (first === last ? `${first}` : `${first}-${last}`)).join(",");
}

export function dashcamSelectedDownloadUrl(route, segments, kinds) {
  // One file needs no ZIP around it.
  if (segments.length === 1 && kinds.length === 1) {
    return `/api/dashcam/download/${encodeURIComponent(segments[0])}/${kinds[0]}`;
  }
  const query = new URLSearchParams({ route, segments: dashcamSegmentNumbers(segments) });
  for (const kind of kinds) query.append("kind", kind);
  return `/api/dashcam/download-selected?${query}`;
}

export function dashcamDownloadLabel() {
  return getUIText("dashcam_download_range", "Download dashcam range");
}

export function openDashcamDownload({ bounds, source, selectedCount = 0 } = {}) {
  const t = (key, fallback, vars) => getUIText(key, fallback, vars);
  const label = (key, fallback) => escapeHtml(t(key, fallback));
  const kindLabels = Object.fromEntries(DOWNLOAD_KINDS.map(([kind, key, fallback]) => [kind, t(key, fallback)]));
  const midnight = Date.parse(`${dashcamDownloadFields(Math.floor(Date.now() / 1000)).date}T00:00:00+09:00`) / 1000;
  const start = dashcamDownloadFields(bounds?.startEpoch ?? midnight);
  const end = dashcamDownloadFields(bounds?.endEpoch ?? midnight + 24 * 60 * 60);
  const dialog = document.createElement("dialog");
  dialog.className = "dashcam-download-dialog";
  dialog.setAttribute("aria-labelledby", "dashcamDownloadTitle");
  dialog.innerHTML = `
    <form class="dashcam-download-form">
      <h2 id="dashcamDownloadTitle" tabindex="-1" autofocus>${escapeHtml(dashcamDownloadLabel())}</h2>
      ${source ? `<p class="dashcam-download-source">${escapeHtml(source)}</p>` : ""}
      ${bounds && selectedCount > 1 ? `<p>${label("dashcam_download_between_selected", "The suggested time range also includes any recordings between the selected segments.")}</p>` : ""}
      <p>${label("dashcam_download_kst", "Korea Standard Time (KST, UTC+9)")}</p>
      <p>${label("dashcam_download_whole", "Includes whole original segments and may include additional footage and location data.")}</p>
      <fieldset>
        <legend>${label("dashcam_download_start", "Start")}</legend>
        <div class="dashcam-download-fields">
          <input class="input-text" name="startDate" type="date" aria-label="${label("dashcam_download_start_date", "Start date")}" value="${start.date}" required>
          <input class="input-text" name="startTime" type="time" step="1" aria-label="${label("dashcam_download_start_time", "Start time")}" value="${start.time}" required>
        </div>
      </fieldset>
      <fieldset>
        <legend>${label("dashcam_download_end", "End")}</legend>
        <div class="dashcam-download-fields">
          <input class="input-text" name="endDate" type="date" aria-label="${label("dashcam_download_end_date", "End date")}" value="${end.date}" required>
          <input class="input-text" name="endTime" type="time" step="1" aria-label="${label("dashcam_download_end_time", "End time")}" value="${end.time}" required>
        </div>
      </fieldset>
      <fieldset class="dashcam-download-kinds">
        <legend>${label("dashcam_download_files", "Original files")}</legend>
        ${DOWNLOAD_KINDS.map(([kind]) => `<label><input type="checkbox" name="kind" value="${kind}" checked> ${escapeHtml(kindLabels[kind])}</label>`).join("")}
      </fieldset>
      <div class="dashcam-download-result" aria-live="polite">
        <p data-download-status></p>
        <p data-download-included hidden></p>
        <p data-download-gaps hidden></p>
        <p data-download-missing hidden></p>
        <p data-download-untimed hidden></p>
      </div>
      <div class="dashcam-download-actions">
        <button type="button" class="smallBtn" data-download-close>${label("dashcam_download_close", "Close")}</button>
        <button type="submit" class="smallBtn">${label("dashcam_download_preview", "Check files")}</button>
        <a class="smallBtn btn--filled" data-download-link download hidden>${label("dashcam_download_tar", "Download TAR")}</a>
      </div>
    </form>`;

  const form = dialog.querySelector("form");
  const link = dialog.querySelector("[data-download-link]");
  let previewRequest;

  const show = (part, value = "") => {
    const element = dialog.querySelector(`[data-download-${part}]`);
    element.textContent = value;
    element.hidden = !value;
  };
  const invalidate = () => {
    previewRequest?.abort();
    link.hidden = true;
    link.removeAttribute("href");
    for (const part of ["status", "included", "gaps", "missing", "untimed"]) show(part);
  };
  const checkFiles = async () => {
    invalidate();
    const fields = new FormData(form);
    const from = `${fields.get("startDate")}T${fields.get("startTime")}`;
    const until = `${fields.get("endDate")}T${fields.get("endTime")}`;
    if (!(Date.parse(`${from}+09:00`) < Date.parse(`${until}+09:00`))) {
      show("status", t("dashcam_download_invalid_time", "The end must be after the start."));
      return;
    }
    const kinds = fields.getAll("kind");
    if (!kinds.length) {
      show("status", t("dashcam_download_pick_file", "Select at least one file type."));
      return;
    }
    const query = new URLSearchParams({ start: from, end: until });
    for (const kind of kinds) query.append("kind", kind);
    const controller = new AbortController();
    previewRequest = controller;
    show("status", t("dashcam_download_checking", "Checking recordings…"));
    try {
      const response = await fetch(`/api/dashcam/download-preview?${query}`, { signal: controller.signal });
      if (!response.ok) throw new Error(`HTTP ${response.status}`);
      const plan = await response.json();
      if (controller.signal.aborted) return;
      const size = sizeLabel(plan.bytes);
      const segments = plan.segments.filter((segment) => Object.keys(segment.files).length).length;
      show("status", plan.fileCount
        ? t("dashcam_download_count", "{segments} segments · {files} files · {size}", { segments, files: plan.fileCount, size })
        : t("dashcam_download_empty", "No selected files are available in this range."));
      if (plan.included.length) {
        show("included", `${t("dashcam_download_included", "Included recording ranges (KST)")}\n${rangeLabels(plan.included)}`);
      }
      if (plan.gaps.length) {
        show("gaps", `${t("dashcam_download_gaps", "Uncovered requested times (KST)")}\n${rangeLabels(plan.gaps)}`);
      }
      const missing = kinds.filter((kind) => plan.missing[kind]).map((kind) => t(
        "dashcam_download_missing_kind", "{kind} ({count} segments)", { kind: kindLabels[kind], count: plan.missing[kind] },
      ));
      if (missing.length) {
        show("missing", `${t("dashcam_download_missing", "Unavailable files")}\n${missing.join("\n")}`);
      }
      if (plan.untimedCount) show("untimed", t(
        "dashcam_download_untimed", "{count} stored segments have no usable timestamp.", { count: plan.untimedCount },
      ));
      if (plan.fileCount) {
        link.href = `/api/dashcam/download-range?${query}`;
        link.hidden = false;
      }
    } catch {
      if (!controller.signal.aborted) show("status", t("dashcam_download_failed", "Could not check recordings. Try again."));
    }
  };
  form.addEventListener("input", invalidate);
  form.addEventListener("submit", (event) => {
    event.preventDefault();
    void checkFiles();
  });
  dialog.querySelector("[data-download-close]").addEventListener("click", () => dialog.close());
  const completion = new Promise((resolve) => {
    dialog.addEventListener("close", () => {
      previewRequest?.abort();
      dialog.remove();
      resolve();
    }, { once: true });
  });
  document.body.append(dialog);
  dialog.showModal();
  if (bounds) void checkFiles();
  return completion;
}

// Downloads exactly the picked segments. The time-range dialog above also takes
// every recording between them.
export function openSelectedSegmentsDownload({ route, segments }) {
  const t = (key, fallback, vars) => getUIText(key, fallback, vars);
  const dialog = document.createElement("dialog");
  dialog.className = "dashcam-download-dialog";
  dialog.setAttribute("aria-labelledby", "dashcamDownloadTitle");
  dialog.innerHTML = `
    <form class="dashcam-download-form" method="dialog">
      <h2 id="dashcamDownloadTitle" tabindex="-1" autofocus>${escapeHtml(t("download", "Download"))}</h2>
      <p class="dashcam-download-source">${escapeHtml(t("dashcam_download_selected", "{count} segments selected", { count: segments.length }))}</p>
      <fieldset class="dashcam-download-kinds dashcam-download-kinds--rows">
        <legend>${escapeHtml(t("dashcam_download_files", "Original files"))}</legend>
        ${SELECTED_DOWNLOAD_KINDS.map(([kind, key, fallback]) => `<label><input type="checkbox" name="kind" value="${kind}" disabled> <span>${escapeHtml(t(key, fallback))}</span> <small data-download-size="${kind}"></small></label>`).join("")}
      </fieldset>
      <div class="dashcam-download-result" aria-live="polite"><p data-download-status></p></div>
      <div class="dashcam-download-actions">
        <button type="submit" class="smallBtn">${escapeHtml(t("dashcam_download_close", "Close"))}</button>
        <a class="smallBtn btn--filled" data-download-link download hidden>${escapeHtml(t("download", "Download"))}</a>
      </div>
    </form>`;

  const status = dialog.querySelector("[data-download-status]");
  const link = dialog.querySelector("[data-download-link]");
  const inputs = [...dialog.querySelectorAll('input[name="kind"]')];
  const controller = new AbortController();
  let available = {};

  const update = () => {
    const kinds = inputs.filter((input) => input.checked).map((input) => input.value);
    const files = kinds.reduce((total, kind) => total + available[kind].files, 0);
    const bytes = kinds.reduce((total, kind) => total + available[kind].bytes, 0);
    link.hidden = !files;
    if (files) link.href = dashcamSelectedDownloadUrl(route, segments, kinds);
    else link.removeAttribute("href");
    status.textContent = files
      ? t("dashcam_download_total", "{files} files · {size}", { files, size: sizeLabel(bytes) })
      : t("dashcam_download_pick_file", "Select at least one file type.");
  };
  const load = async () => {
    status.textContent = t("dashcam_download_checking", "Checking recordings…");
    try {
      const query = new URLSearchParams({ route, segments: dashcamSegmentNumbers(segments) });
      const response = await fetch(`/api/dashcam/download-selected-preview?${query}`, { signal: controller.signal });
      if (!response.ok) throw new Error(`HTTP ${response.status}`);
      available = (await response.json()).kinds;
      for (const input of inputs) {
        const { files, bytes } = available[input.value];
        input.disabled = !files;
        input.checked = files > 0 && SELECTED_DOWNLOAD_DEFAULTS.has(input.value);
        dialog.querySelector(`[data-download-size="${input.value}"]`).textContent = files
          ? t("dashcam_download_total", "{files} files · {size}", { files, size: sizeLabel(bytes) })
          : t("dashcam_download_none", "None");
      }
      update();
    } catch {
      if (!controller.signal.aborted) {
        status.textContent = t("dashcam_download_failed", "Could not check recordings. Try again.");
      }
    }
  };
  dialog.querySelector("fieldset").addEventListener("change", update);
  // The browser takes over the download, so the dialog is done after the tap.
  link.addEventListener("click", () => setTimeout(() => dialog.close()));
  const completion = new Promise((resolve) => {
    dialog.addEventListener("close", () => {
      controller.abort();
      dialog.remove();
      resolve();
    }, { once: true });
  });
  document.body.append(dialog);
  dialog.showModal();
  void load();
  return completion;
}
