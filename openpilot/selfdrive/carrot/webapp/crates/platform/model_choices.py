"""Prebuild only. Read literals without importing the device's launch or model code."""
import ast
import json
import os
from pathlib import Path
import sys


def string(value):
    if not isinstance(value, str) or not value.isprintable() or not value:
        raise ValueError("invalid model identifier or label")
    return json.dumps(value, ensure_ascii=False)


def table(name, values):
    pairs = ", ".join(f"({string(key)}, {string(label)})" for key, label in values.items())
    return f"const {name}: &[(&str, &str)] = &[{pairs}];\n"


NAMES = ("INTERNAL", "INTERNAL_DEFAULT", "SUNNYPILOT", "PINNED_SUNNYPILOT")
catalog = ast.parse(Path(sys.argv[1]).read_text(encoding="utf-8"), sys.argv[1])
values = {node.targets[0].id: ast.literal_eval(node.value) for node in catalog.body
          if isinstance(node, ast.Assign) and isinstance(node.targets[0], ast.Name) and node.targets[0].id in NAMES}
if values["INTERNAL_DEFAULT"] not in values["INTERNAL"] or values["SUNNYPILOT"] in values["INTERNAL"]:
    raise ValueError("inconsistent driving model choices")

(Path(os.environ["OUT_DIR"]) / "model_choices.rs").write_text(
    table("INTERNAL", values["INTERNAL"])
    + table("PINNED_SUNNYPILOT", values["PINNED_SUNNYPILOT"])
    + f"const INTERNAL_DEFAULT: &str = {string(values['INTERNAL_DEFAULT'])};\n"
    + f"const SUNNYPILOT: &str = {string(values['SUNNYPILOT'])};\n",
    encoding="utf-8",
)
