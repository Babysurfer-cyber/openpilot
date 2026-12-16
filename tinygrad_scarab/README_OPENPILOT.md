# Pinned tinygrad for the Scarab driving model

This directory is an unmodified copy of [tinygrad](https://github.com/tinygrad/tinygrad) at
`ec91b74b5b6b0fc924b72d3f27689679ca2438b9` (2026-11-02), the revision upstream openpilot pinned
when it merged these driving model weights (commaai/openpilot `c162fdcc`).

Only these upstream paths are included:

* `tinygrad/` (the package)
* `examples/__init__.py` and `examples/openpilot/` (`compile_onnx.py`, `compile_warp.py`, `helpers.py`, ...)
* `LICENSE` (MIT)

`SHA256SUMS` lists every copied file with the hash it has in the upstream tree. Check it with:

```
cd tinygrad_scarab && grep -v SHA256SUMS SHA256SUMS | sha256sum -c --quiet
```

The driving model is compiled (SCons, `selfdrive/modeld/SConscript`) and run (`selfdrive/modeld/modeld.py`)
with this runtime only. Driver monitoring keeps `tinygrad_repo/`. modeld restarts itself in a fresh interpreter
before selecting this runtime, so the two versions are never imported into the same process.

`selfdrive/modeld/scarab_check.py` compiles the model and both camera warps into a separate directory and runs
them with the same code modeld uses (synthetic frames, timing, output and reset checks). It touches no openpilot
params or installed files, so it can be run on a device from a fresh checkout before switching branches.
