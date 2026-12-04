'''sliders.py   (final)

   A small Tk window for the muscle-up with two sliders: the pelvis
   height at the bottom (hang) and at the top (support).  Drag either
   past the marked reach limit to test the straight-arm cases in one
   motion: too low at the bottom, too high at the top.

   The window runs in its own thread (Tk calls stay in that thread).  The
   node reads .bottom / .top every step and writes .cmd / .actual for the
   readout; plain floats, so no locking is needed.
'''

import threading


class Sliders():
    def __init__(self, bottom, top, bottom_reach, top_reach):
        (self.bottom, self.top) = (bottom, top)
        self.default            = (bottom, top)
        (self.breach, self.treach) = (bottom_reach, top_reach)
        (self.cmd, self.actual) = (None, None)
        self.ok = True
        threading.Thread(target=self.run, daemon=True).start()

    def run(self):
        try:
            import tkinter as tk
            root = tk.Tk()
        except Exception as e:            # no tkinter / no display: run without
            self.ok = False
            self.error = str(e)
            return
        root.title('Muscle-up heights')

        def slider(row, text, lo, hi, value, reach, side, setter):
            tk.Label(root, text=text, font=('Sans', 11, 'bold')).grid(
                row=row, column=0, sticky='w', padx=10, pady=(10, 0))
            var = tk.DoubleVar(value=value)
            s = tk.Scale(root, from_=lo, to=hi, resolution=0.01, orient='horizontal',
                         length=380, variable=var, command=lambda v: setter(float(v)))
            s.grid(row=row + 1, column=0, padx=10)
            tk.Label(root, text=f'arms straight at z ≈ {reach:+.2f}  '
                                f'({side} that is out of reach)', fg='gray30').grid(
                row=row + 2, column=0, sticky='w', padx=10)
            return var

        vb = slider(0, 'Bottom (hang) pelvis z, m', -1.20, -0.50, self.bottom,
                    self.breach, 'below', lambda v: setattr(self, 'bottom', v))
        vt = slider(3, 'Top (support) pelvis z, m', -0.05,  0.60, self.top,
                    self.treach, 'above', lambda v: setattr(self, 'top', v))

        def reset():
            (b, t) = self.default
            vb.set(b); vt.set(t)
            (self.bottom, self.top) = (b, t)
        tk.Button(root, text='Reset to the normal muscle-up', command=reset).grid(
            row=6, column=0, pady=8)

        status = tk.Label(root, text='', font=('Mono', 10), justify='left')
        status.grid(row=7, column=0, sticky='w', padx=10, pady=(0, 10))

        def poll():
            if self.cmd is not None:
                short = self.cmd - self.actual
                txt = (f'commanded z {self.cmd:+.3f}   actual z {self.actual:+.3f}\n'
                       + (f'OUT OF REACH: torso stops {100*abs(short):.1f} cm '
                          + ('above' if short < 0 else 'below') + ' the target'
                          if abs(short) > 0.01 else 'in reach'))
                status.config(text=txt, fg='firebrick' if abs(short) > 0.01 else 'darkgreen')
            root.after(100, poll)
        poll()
        root.mainloop()
