"""Native steering-calibration measurements and validation report."""
import json
import tkinter as tk
from tkinter import ttk, messagebox

from .v5_steering_calibration import ACTIVE, CANDIDATE, load_active, fit_logs, recent_logs, activate, command_for


class SteeringCalibrationWindow(tk.Toplevel):
    def __init__(self, app):
        super().__init__(app)
        self.app=app
        self.backend=app.backend
        self.report=None
        self.was_running=False
        self.title('Steering calibration')
        self.geometry(f'680x{min(650,self.winfo_screenheight()-90)}')
        self.minsize(520,420)
        self.transient(app)
        self.protocol('WM_DELETE_WINDOW',self.close)
        outer=ttk.Frame(self,padding=16)
        outer.pack(fill='both',expand=True)
        ttk.Label(outer,text='Steering calibration',font=('Segoe UI',15,'bold')).pack(anchor='w')
        ttk.Label(outer,wraplength=620,text='Measures gamepad input against the steering reported by Forza. '
                  'A held-out recording checks the fitted left and right curves.').pack(fill='x',pady=(5,12))
        buttons=ttk.Frame(outer)
        buttons.pack(fill='x')
        self.fit_button=ttk.Button(buttons,text='Fit recent driving logs',command=self.fit_recent)
        self.fit_button.grid(row=0,column=0,padx=(0,8),pady=4,sticky='ew')
        key=self.backend.hotkeys.calibration_key
        self.measure_button=ttk.Button(buttons,text=f'Start parked measurement · {key}',command=self.measure)
        self.measure_button.grid(row=0,column=1,pady=4,sticky='ew')
        buttons.columnconfigure((0,1),weight=1)
        ttk.Label(outer,wraplength=620,text=f'Park the car in Forza and press {key} to start or stop measurement. '
                  'The test holds the brake and sweeps steering for about 50 seconds. '
                  'F8 or physical steering, throttle or brake stops the test.').pack(fill='x',pady=8)
        self.phase=tk.StringVar(value='Ready')
        ttk.Label(outer,textvariable=self.phase,wraplength=620).pack(fill='x',pady=5)
        self.progress=ttk.Progressbar(outer,maximum=100)
        self.progress.pack(fill='x')
        self.readings=tk.StringVar()
        ttk.Label(outer,textvariable=self.readings).pack(anchor='w',pady=5)
        footer=ttk.Frame(outer)
        footer.pack(side='bottom',fill='x',pady=(10,0))
        self.use_button=ttk.Button(footer,text='Use calibration',command=self.use,state='disabled')
        self.use_button.pack(side='left')
        ttk.Button(footer,text='Disable calibration',command=self.disable).pack(side='left',padx=8)
        self.stop_button=ttk.Button(footer,text='Stop measurement',command=self.backend.calibration_runner.stop)
        self.stop_button.pack(side='right')
        self.active_text=tk.StringVar()
        ttk.Label(footer,textvariable=self.active_text).pack(side='bottom',fill='x',pady=7)
        self.details=tk.Text(outer,height=15,wrap='word',font=('Consolas',10),relief='flat',padx=8,pady=8)
        self.details.pack(fill='both',expand=True,pady=6)
        self.refresh_active()
        self.load_report(CANDIDATE)
        self.after(200,self.poll)

    def refresh_active(self):
        active=load_active()
        self.active_text.set('Next drive uses calibration '+active['id'] if active else 'Next drive uses original input mapping')

    def load_report(self,path):
        try:self.show_report(json.loads(path.read_text(encoding='utf8')))
        except (OSError,ValueError,KeyError,TypeError):pass

    def show_report(self,report):
        if not self.winfo_exists():return
        self.report=report
        stats=report['validation']['all']
        lines=['Validation passed' if report['accepted'] else 'Validation needs more consistent measurements',
               f"Input delay   {report['delay_frames']} packets, about {report['delay_ms']:.1f} ms",
               f"Held out      {stats['samples']:,} samples",
               f"Fit RMSE      {100*stats['rmse']:.2f}% of steering",
               f"Original RMSE {100*stats['uncalibrated_rmse']:.2f}% of steering",
               f"95% error     {100*stats['p95_error']:.2f}% of steering",'']
        speeds=report.get('validation_speed_kmh')
        if speeds:lines.insert(-1,f"Tested speeds {speeds[0]:.1f}–{speeds[1]:.1f} km/h")
        for name in ('left','right'):
            side=report[name]
            lines.append(f"{name.capitalize():6}  dead zone {100*side['inner']:.1f}%   exponent {side['exponent']:.3f}")
        if report['accepted']:
            lines.extend(['','Desired game input    Left command   Right command'])
            for amount in (.1,.25,.5,.75,1.):
                lines.append(f"{100*amount:7.0f}%           {100*abs(command_for(-amount,report)):7.1f}%        {100*command_for(amount,report):7.1f}%")
        self.details.configure(state='normal')
        self.details.delete('1.0','end')
        self.details.insert('end','\n'.join(lines))
        self.details.configure(state='disabled')
        self.use_button.configure(state='normal' if report['accepted'] else 'disabled')
        self.phase.set('Calibration ready' if report['accepted'] else 'Validation failed')

    def fit_recent(self):
        if self.app._busy or self.backend.calibrating():return
        self.phase.set('Fitting previous drives and checking the latest held-out session…')
        self.app._background(lambda:fit_logs(recent_logs()),self.show_report)

    def measure(self):
        try:self.backend.start_calibration()
        except (OSError,ValueError,RuntimeError) as exc:
            messagebox.showerror('Steering calibration',str(exc),parent=self)

    def use(self):
        if self.report is None:return
        try:activate(self.report)
        except (OSError,ValueError) as exc:
            messagebox.showerror('Steering calibration',str(exc),parent=self)
            return
        self.refresh_active()

    def disable(self):
        try:ACTIVE.unlink(missing_ok=True)
        except OSError as exc:
            messagebox.showerror('Steering calibration',str(exc),parent=self)
            return
        self.refresh_active()

    def poll(self):
        if not self.winfo_exists():return
        runner=self.backend.calibration_runner
        running=runner.is_running()
        self.stop_button.configure(state='normal' if running else 'disabled')
        self.measure_button.configure(state='disabled' if running else 'normal')
        self.fit_button.configure(state='disabled' if running or self.app._busy else 'normal')
        if running:
            status=dict(runner.live_status)
            self.phase.set(status.get('phase','Starting calibration…'))
            self.progress['value']=status.get('percent',0)
            if 'issued' in status:
                self.readings.set(f"Issued {100*status['issued']:+.1f}%     Reported {100*status['observed']:+.1f}%")
        elif self.was_running:
            status=dict(runner.live_status)
            self.phase.set(status.get('phase','Measurement stopped'))
            if runner.run_dir:
                path=runner.run_dir/'candidate.json'
                if path.exists():
                    self.load_report(path)
        self.was_running=running
        self.after(200,self.poll)

    def close(self):
        if self.backend.calibrating():self.backend.calibration_runner.stop()
        self.destroy()
