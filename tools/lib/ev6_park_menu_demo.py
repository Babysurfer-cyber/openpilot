"""Desktop-only visual demo. No live vehicle data, CAN, Params, or control output.

Run from the repository root: python -m tools.lib.ev6_park_menu_demo
"""
import time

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

    tk.Label(root, text="OFFLINE VISUAL DEMO — NO VEHICLE OUTPUT").pack(padx=16, pady=12)
    tk.Checkbutton(root, text="Synthetic parked state", variable=self.synthetic_ready,
                   command=self.render).pack()
    for value, label in ((0, "0 — Reset / cancel"), (1, "1 — Left preview"), (2, "2 — Right preview")):
      tk.Radiobutton(root, text=label, variable=self.selection, value=value,
                     command=self.render).pack(anchor="w", padx=20)
    tk.Label(root, textvariable=self.display, font=("TkDefaultFont", 28)).pack(pady=12)
    tk.Label(root, textvariable=self.status).pack(pady=8)
    self.render()

  def render(self):
    sample = ParkSample(now=self.clock(), parked=self.synthetic_ready.get())
    result = self.model.update(self.selection.get(), sample)
    self.display.set({0: "—", 1: "←", 2: "→"}[result.display_value])
    self.status.set(result.status)

  def refresh(self):
    self.render()
    self.root.after(100, self.refresh)


if __name__ == "__main__":
  main()
