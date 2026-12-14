import { createSettingsCatalogState } from "./catalog.js";
import { extractSettingChosung, normalizeSettingSearchQuery, settingSearchMatches } from "./match.js";
import { selectProfileApplyValues } from "./apply_plan.js";

const $ = id => document.getElementById(id);
const catalog = createSettingsCatalogState();
const favorites = "즐겨찾기", changed = "기본값과 다른 설정", profile = "저장한 프로필";
const storage = "carrot:" + location.host + ":";
const read = (key, fallback) => {
  try { return JSON.parse(localStorage.getItem(storage + key)) ?? fallback; }
  catch { return fallback; }
};
function remember(key, value) {
  try { localStorage.setItem(storage + key, JSON.stringify(value)); return true; }
  catch { notify("브라우저 저장 공간을 사용할 수 없습니다."); return false; }
}
const stars = new Set(read("stars", []));
let group, items = [], snapshot, editing, timer, saved = read("profile", {}), saving = false;
function notify(text) {
  const target = $("edit").open ? $("diff") : $("notice");
  target.textContent = text;
  if (target.id === "notice") {
    clearTimeout(timer);
    target.hidden = false;
    timer = setTimeout(() => { target.hidden = true; }, 4500);
  }
}
async function request(url, data) {
  const response = await fetch(url, data ? {
    method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(data)
  } : { cache: "no-store" });
  if (!response.ok) throw Error((await response.text()).slice(0, 180));
  return response.json();
}
function button(text, action, style) {
  const element = document.createElement("button");
  element.textContent = text;
  if (style) element.className = style;
  element.onclick = action;
  return element;
}
function drawGroups() {
  const names = [...catalog.peek().groups.map(g => g.group), favorites, changed, profile];
  $("groups").replaceChildren(...names.map(name => {
    const b = button(name, () => {
      group = name;
      $("search").value = "";
      render();
      for (const item of $("groups").children) item.setAttribute("aria-pressed", String(b === item));
    });
    b.setAttribute("aria-pressed", String(name === group));
    return b;
  }));
}
function canSave(item) {
  return snapshot.offroad && Number.isInteger(snapshot.values[item.name]) && !snapshot.fixed.includes(item.name);
}
function differs() {
  const entries = items.map(({name, min, max}) => ({
    key: name, apply: Number.isInteger(saved[name]) && saved[name] >= min && saved[name] <= max &&
      Number.isInteger(snapshot.values[name]) && saved[name] !== snapshot.values[name]
  }));
  return selectProfileApplyValues({entries}, saved);
}
function render() {
  if (!snapshot) return;
  const query = $("search").value.trim();
  const comparing = !query && group === profile;
  const preview = comparing ? differs() : {};
  const results = items.filter(item => {
    if (query) return settingSearchMatches(item.text, item.initials, query);
    if (group === favorites) return stars.has(item.name);
    if (group === changed) return Number.isInteger(snapshot.values[item.name]) && snapshot.values[item.name] !== item.default;
    if (comparing) return Object.hasOwn(preview, item.name);
    return group === item.group;
  });
  $("heading").textContent = query ? "검색 결과" : group;
  $("total").textContent = results.length + "개";
  const list = $("items");
  list.replaceChildren();
  if (!results.length) {
    list.textContent = comparing ? "이 브라우저에 저장한 프로필과 차이가 없거나 저장한 값이 없습니다."
      : group === favorites && !query ? "별표를 누르면 여기에 표시됩니다." : "해당하는 설정이 없습니다.";
  }
  for (const item of results) {
    const {name, title} = item, value = snapshot.values[name];
    const row = document.createElement("div");
    row.className = "row";
    const star = button(stars.has(name) ? "★" : "☆", () => {
      if (stars.has(name)) stars.delete(name); else stars.add(name);
      remember("stars", [...stars]);
      render();
    }, "star");
    star.setAttribute("aria-pressed", String(stars.has(name)));
    star.setAttribute("aria-label", title + " 즐겨찾기");
    const open = () => edit(item, comparing ? preview[name] : value);
    const label = button(title, open, "item");
    const meta = document.createElement("small");
    meta.textContent = (query ? item.group + " · " : "") + name;
    label.append(meta);
    row.append(star, label, button(comparing ? value + " → " + preview[name] : value ?? "—", open, "stored"));
    list.append(row);
  }
}
async function load() {
  if ($("reload").disabled || saving) return;
  $("reload").disabled = true;
  try {
    const [data, values] = await Promise.all([request("/api/settings"), request("/api/carrot/values")]);
    catalog.commit(data);
    snapshot = values;
    group ??= data.groups[0].group;
    items = Object.values(data.items_by_group).flat().map(item => {
      const text = normalizeSettingSearchQuery([item.title, item.name, item.group, item.descr, item.etitle].join(" "));
      return {...item, text, initials: extractSettingChosung(text)};
    });
    $("status").textContent = values.offroad ? "설정 가능" : "읽기 전용";
    $("status").classList.toggle("ready", values.offroad);
    $("hint").textContent = !data.has_params ? "콤마 설정 저장소에 연결하지 못했습니다." : values.offroad
      ? "항목을 눌러 값을 확인하고 저장하세요. ↻ 버튼으로 당근앱에서 변경한 값을 불러옵니다."
      : "시동을 끄고 콤마가 오프로드 상태가 되면 설정을 변경할 수 있습니다.";
    drawGroups();
    render();
  } catch (error) {
    $("status").textContent = "연결 확인";
    if (snapshot) snapshot.offroad = false;
    notify(error.message);
  } finally { $("reload").disabled = false; }
}
function edit(item, next) {
  editing = item;
  $("title").textContent = item.title;
  $("description").textContent = item.descr;
  $("key").textContent = item.name;
  const input = $("value");
  input.min = item.min;
  input.max = item.max;
  input.value = next ?? "";
  $("range").textContent = item.min + " ~ " + item.max + " · 기본 " + item.default;
  for (const id of ["value","more","less","reset"]) $(id).disabled = !canSave(item);
  $("reset").disabled ||= item.default < item.min || item.default > item.max;
  refreshDiff();
  $("edit").showModal();
}
function refreshDiff() {
  const current = snapshot.values[editing.name], next = $("value").valueAsNumber;
  $("apply").disabled = !canSave(editing) || !Number.isInteger(next) || next === current || !$("value").validity.valid;
  $("diff").textContent = !canSave(editing) ? "이 항목은 지금 읽기 전용입니다."
    : "현재 " + current + " → " + ($("value").value || "값 입력");
}
function step(direction) {
  const input = $("value");
  const next = (Number.isFinite(input.valueAsNumber) ? input.valueAsNumber : editing.default) + direction * editing.unit;
  input.value = Math.min(editing.max, Math.max(editing.min, next));
  refreshDiff();
}
$("more").onclick = () => step(1);
$("less").onclick = () => step(-1);
$("reset").onclick = () => { $("value").value = editing.default; refreshDiff(); };
$("value").oninput = refreshDiff;
$("close").onclick = () => $("edit").close();
$("change").onsubmit = async event => {
  event.preventDefault();
  if (saving || $("apply").disabled) return;
  const name = editing.name, value = $("value").valueAsNumber;
  saving = true;
  $("apply").disabled = true;
  try {
    const result = await request("/api/carrot/setting", {name, value, previous: snapshot.values[name]});
    snapshot.values[name] = result.value;
    $("edit").close();
    render();
    notify(name + " 저장 완료");
  } catch (error) { notify(error.message); }
  finally { saving = false; }
};
$("capture").onclick = () => {
  if (!snapshot || !Object.keys(snapshot.values).length) return;
  if (confirm("현재 설정을 이 브라우저에 저장할까요? 이전 프로필은 교체됩니다. 저장한 프로필에서 다른 항목을 하나씩 적용할 수 있습니다.")
      && remember("profile", snapshot.values)) {
    saved = {...snapshot.values};
    notify("이 브라우저에 저장했습니다.");
    render();
  }
};
$("search").oninput = render;
$("reload").onclick = load;
window.addEventListener("pageshow", event => { if (event.persisted && !$("edit").open) load(); });
load();
