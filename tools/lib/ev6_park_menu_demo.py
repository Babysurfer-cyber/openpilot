"""Desktop-only visual demo. No live vehicle data, CAN, Params, or control output.

Run from the repository root: python -m tools.lib.ev6_park_menu_demo
"""
import time

from tools.lib.ev6_ecu_path_review import Evidence, Reply, Stream
from tools.lib.ev6_lamp_observation import LampObservation, ReviewSettings
from tools.lib.ev6_offline_report import build_report
from tools.lib.ev6_park_menu_preview import ParkMenuPreview, ParkSample


def main():
  import tkinter as tk

  root = tk.Tk()
  root.title("EV6 parked menu — offline preview")
  panel = PreviewPanel(root)
  panel.refresh()
  root.mainloop()


class PreviewPanel:
  def __init__(self, root, clock=time.monotonic):
    import tkinter as tk

    self.root = root
    self.clock = clock
    self.model = ParkMenuPreview()
    self.selection = tk.IntVar(master=root, value=0)
    self.synthetic_ready = tk.BooleanVar(master=root, value=True)
    self.status = tk.StringVar(master=root)
    self.display = tk.StringVar(master=root)
    self.report_enabled = tk.BooleanVar(master=root, value=False)
    self.report_text = tk.StringVar(master=root)
    self.preview_value = 0

    tk.Label(root, text="OFFLINE VISUAL DEMO — NO VEHICLE OUTPUT").pack(padx=16, pady=12)
    tk.Checkbutton(root, text="Synthetic parked state", variable=self.synthetic_ready,
                   command=self.render).pack()
    for value, label in ((0, "0 — Reset / cancel"), (1, "1 — Left preview"), (2, "2 — Right preview")):
      tk.Radiobutton(root, text=label, variable=self.selection, value=value,
                     command=self.render).pack(anchor="w", padx=20)
    tk.Label(root, textvariable=self.display, font=("TkDefaultFont", 28)).pack(pady=12)
    tk.Label(root, textvariable=self.status).pack(pady=8)
    report_frame = tk.LabelFrame(root, text="Synthetic report only — no verified ECU evidence")
    report_frame.pack(fill="x", padx=16, pady=12)
    tk.Checkbutton(report_frame, text="Show offline report", variable=self.report_enabled,
                   command=self.render_report).pack(anchor="w")
    tk.Label(report_frame, textvariable=self.report_text, justify="left").pack(anchor="w", padx=8, pady=8)
    self.render()

  def render(self):
    sample = ParkSample(now=self.clock(), parked=self.synthetic_ready.get())
    result = self.model.update(self.selection.get(), sample)
    self.display.set({0: "—", 1: "←", 2: "→"}[result.display_value])
    self.status.set(result.status)
    self.preview_value = result.display_value
    self.render_report()

  def render_report(self):
    # The demo is synthetic; never present it as verified physical ECU evidence.
    evidence = Evidence(Reply.UNKNOWN, Stream.UNKNOWN, False, False, False)
    observation = LampObservation(self.preview_value == 1, self.preview_value == 2,
                                  False, False, False, True)
    report = build_report(ReviewSettings(self.report_enabled.get()), evidence, observation)
    self.report_text.set(f"Report: {report.status}\nEvidence: {report.evidence_quality}\nSynthetic lamp: {report.lamps.lamp}")

  def refresh(self):
    self.render()
    self.root.after(100, self.refresh)


if __name__ == "__main__":
  main()
