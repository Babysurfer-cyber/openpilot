import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import test from "node:test";
import vm from "node:vm";
import { settingUnits, isMetricValue } from "../src/features/settings/units.js";

const page = readFileSync(new URL("../js/pages/setting.js", import.meta.url), "utf8");
const catalog = JSON.parse(readFileSync(new URL("../../../carrot_settings.json", import.meta.url), "utf8"));
const item = (name) => catalog.params.find((p) => p.name === name);
function fn(name, indent = "") {
  const start = page.search(new RegExp(`^${indent}(?:async )?function ${name}\\(`, "m"));
  assert.ok(start >= 0, name);
  return page.slice(start, page.indexOf(`\n${indent}}`, start) + indent.length + 2);
}

test("fixed-unit settings convert, existing selected-unit cruise presets do not convert twice", () => {
  assert.equal(settingUnits(item("AutoNaviSpeedBumpSpeed"), false).format(35), "21.75mph");
  for (const name of ["CruiseSpeed1", "CruiseSpeed5", "CruiseSpeedUnit", "AutoGasTokSpeed"]) {
    assert.equal(settingUnits(item(name), false).format(30), "30mph", name);
    assert.equal(settingUnits(item(name), true).format(30), "30km/h", name);
  }
  assert.equal(settingUnits(item("StopDistanceCarrot"), false).format(600), "19.685ft");
  // No setting is in metres here (ms-xy1.0 removed the rear camera hold and the right lane change distance); keep both branches covered.
  const metres = (max) => settingUnits({ name: "Distance", display_unit: "distanceM", min: 0, max, unit: 10 }, false);
  assert.equal(metres(300).format(300), "984.252ft");
  assert.equal(metres(2000).format(1609), "0.99979mi");
  assert.equal(settingUnits(item("AutoRoadSpeedLimitOffset"), false).format(-1), "-1");
});

test("all convertible integer values round-trip without changing saved settings", () => {
  for (const p of catalog.params.filter((p) => ["speedKph", "distanceCm", "distanceM", "speedSelected"].includes(p.display_unit))) {
    for (const metric of [true, false]) {
      const units = settingUnits(p, metric);
      for (let raw = p.min; raw <= p.max; raw++) {
        assert.equal(Math.round(units.toRaw(units.number(raw))), raw, `${p.name}:${raw}:${metric}`);
      }
    }
  }
  assert.equal(isMetricValue("0"), false);
  assert.equal(isMetricValue("1"), true);
});

test("real number dialog converts edited mph back to km/h, but no-op and cancel never write", async () => {
  const p = item("AutoNaviSpeedBumpSpeed");
  for (const [input, expected] of [["25", 40], ["21.75", null], [null, null], ["", null], ["bogus", null], ["1000", 100]]) {
    const writes = [];
    const context = vm.createContext({
      p, val: { dataset: { rawValue: "35" } }, title: "Bump", name: p.name, rangeMeta: "mph",
      getSettingUnits: () => settingUnits(p, false), getUIText: (_, fallback) => fallback,
      appPrompt: async (_, options) => { assert.equal(options.defaultValue, "21.75"); return input; },
      showAppToast() {}, commitSettingValue: async (value) => writes.push(value),
    });
    vm.runInContext(fn("normalizeSettingNumericValue"), context);
    context.normalizeSettingValue = (value) => context.normalizeSettingNumericValue(value, p);
    vm.runInContext(fn("promptSettingValue", "    "), context);
    await context.promptSettingValue();
    assert.deepEqual(writes, expected == null ? [] : [expected]);
  }
});

test("history, defaults and profile rows format raw values through the same converter", () => {
  const context = vm.createContext({ LANG: "en", getDeclaredSettingOptionLabel: () => null,
    getSettingUnits: (p) => settingUnits(item(p.name), false) });
  vm.runInContext(fn("formatSettingDisplayValue"), context);
  assert.equal(context.formatSettingDisplayValue({ name: "AutoNaviSpeedBumpSpeed" }, 35), "21.75mph");
  assert.equal(context.formatSettingDisplayValue({ name: "CruiseSpeed3" }, 65), "65mph");
});
