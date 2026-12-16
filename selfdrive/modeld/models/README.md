## Neural networks in openpilot
To view the architecture of the ONNX networks, you can use [netron](https://netron.app/)

## Driving Model: Scarab (`driving_supercombo.onnx`)
A single graph that keeps its own temporal history. modeld feeds it the current frames and
desire pulse; the recurrent state outputs are written back into the state inputs on the GPU.
It is compiled and run with the pinned tinygrad in `tinygrad_scarab/` (see `selfdrive/modeld/scarab_runtime.py`).

* sha256 `586696c9557db8523c1bf47d21e6dcb6bfd7a6076eab39e550dbaa21cf80840c`, 69,699,274 bytes
* checkpoint `22843c35-4236-4971-bc3b-934fb0cddfc2/40960/b387361f-2abe-4fd3-b341-2f920dcd4aea/1`

### Inputs
* **new_img** uint8 2 * 6 * 128 * 256: the warped road and wide road frames, YUV420 in 6 channels
  (channels 0-3 full-res Y as Y[::2, ::2], Y[::2, 1::2], Y[1::2, ::2], Y[1::2, 1::2]; 4 half-res U; 5 half-res V)
* **desire** float32 8: one-hot desire, sent only on its rising edge
* **traffic_convention** float32 1 * 2: one-hot right-hand / left-hand traffic
* **action_t** float32 1 * 2: lateral and longitudinal times at which the action outputs apply
* **state_img_q** uint8 2 * 5 * 6 * 128 * 256, **state_desire_q** float32 132 * 1 * 8, **state_feat_q** float32 128 * 1 * 512:
  recurrent history, fed back from **next_state_img_q**, **next_state_desire_q** and **next_state_feat_q**

### Output
**outputs** float32 1 * 2580. The slices are stored in the ONNX `output_slices` metadata; see
**parse_supercombo_outputs** in `parse_model_outputs.py`. `action` (4 values, not parsed) holds the lateral acceleration
in [0] and the acceleration in [1] at `action_t`; modeld turns them into `modelV2.action` as upstream does.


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
