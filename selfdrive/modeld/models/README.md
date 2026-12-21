## Neural networks in openpilot
To view the architecture of the ONNX networks, you can use [netron](https://netron.app/)

## Driving model — Chronos 1.1 (C1.1)

This branch uses the [sunnypilot Chronos 1.1 graph](https://github.com/sunnypilot/sunnypilot/commit/cc2fd49db586d9d01ef97d90a0fb98cbe11f92c2).
This branch includes the complete model as 15 binary parts under `chronos_1_1.onnx.parts/`.
SCons assembles the ONNX locally and verifies its size and SHA-256 before compilation. No model download is needed.
SCons verifies SHA-256 `cb378ef6182cc184bce539bd3868f4e4cf537e90d7520b3be58919e6cf4f3de1` before compiling with the pinned
`tinygrad_scarab/` runtime. The checkpoint is `01ffae4b-74e3-f516-6336-fdfaccdeadb7/101`.
The model and warp files have their own names. A missing or mismatched graph stops the build.
Custom models in `/data/models` are ignored.

### Inputs and outputs

The two 512 × 256 road images use the existing YUV420 path. Chronos additionally receives
a calibrated crop of the main camera for `light_img` (focal length 1000, principal point 256, 200).
The crop uses the [sunnypilot light camera geometry](https://github.com/sunnypilot/sunnypilot/blob/5964b41c4a13274b9b4b9378b200897c4b2b9cd3/openpilot/sunnypilot/modeld_v2/light_frame.py).
The model receives desire pulses, traffic convention and action times.
Separate device buffers alternate for image, desire, feature, light, curve, calm and turn history.
The 2,580 outputs are decoded with the graph's slice metadata. Action elements 0 and 1
provide lateral and longitudinal acceleration to the existing planner and controller interfaces.

### Offroad verification

From the checkout, run `python3 selfdrive/modeld/scarab_check.py --frames 200` with openpilot stopped.
The inherited script name identifies the runtime. Check for the Chronos checkpoint, finite outputs,
repeatable state reset and device frame times within 50 ms. A CPU test does not establish device timing.
No road validation is implied.

## Driver Monitoring Model
* .onnx model can be run with onnx runtimes
* .dlc file is a pre-quantized model and only runs on qualcomm DSPs

### input format
* single image W = 1440 H = 960 luminance channel (Y) from the planar YUV420 format:
  * full input size is 1440 * 960 = 1382400
  * normalized ranging from 0.0 to 1.0 in float32 (onnx runner) or ranging from 0 to 255 in uint8 (snpe runner)
* camera calibration angles (roll, pitch, yaw) from liveCalibration: 3 x float32 inputs

### output format
* 84 x float32 outputs = 2 + 41 * 2 ([parsing example](https://github.com/commaai/openpilot/blob/22ce4e17ba0d3bfcf37f8255a4dd1dc683fe0c38/selfdrive/modeld/models/dmonitoring.cc#L33))
  * for each person in the front seats (2 * 41)
    * face pose: 12 = 6 + 6
      * face orientation [pitch, yaw, roll] in camera frame: 3
      * face position [dx, dy] relative to image center: 2
      * normalized face size: 1
      * standard deviations for above outputs: 6
    * face visible probability: 1
    * eyes: 20 = (8 + 1) + (8 + 1) + 1 + 1
      * eye position and size, and their standard deviations: 8
      * eye visible probability: 1
      * eye closed probability: 1
    * wearing sunglasses probability: 1
    * face occluded probability: 1
    * touching wheel probability: 1
    * paying attention probability: 1
    * (deprecated) distracted probabilities: 2
    * using phone probability: 1
    * distracted probability: 1
  * common outputs 1
    * left hand drive probability: 1
