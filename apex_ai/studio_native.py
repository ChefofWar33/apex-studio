"""APEX AI 5.0: four-page native Windows application.

Drive / Vehicles / Tracks / Import and Export. Only Vehicle Models and Telemetry
appear in import/export. All recorded timestamps are real-world local time.
"""
from __future__ import annotations
from datetime import datetime
from pathlib import Path
import ctypes,json,math,queue,re,sys,threading,time,tkinter as tk
from tkinter import ttk,filedialog,messagebox,simpledialog,font as tkfont
sys.path.insert(0,str(Path(__file__).resolve().parent.parent))
from apex_ai.v5_backend import ApexBackend
from apex_ai.v5_vehicle import vehicle_history,save_generation_note,delete_vehicle_models,driving_profile,load_profile,vehicle_dir
from apex_ai.v5_learning_history import event_rows,significant_change,measurements,HISTORY_WINDOW_LIMIT
from apex_ai.v5_library import library_tracks,reference_tracks,preferred_reference,TrackRecognizer
from apex_ai.paths import ROOT, DATA
from apex_ai.v5_track_map_view import TrackMapView,lap_time
from apex_ai.live_frames import newest_frame
from apex_ai.map_overlay import MapOverlay
from apex_ai.version import VERSION
from apex_ai.v5_online_limits import read_limits, percentile
from apex_ai.v5_vehicle_saves import saved_values, rename_values, delete_values
from apex_ai.v5_grip import grip_g, planning_grip_g, grip_speed_bucket, grip_parabola, grip_fit_points, corner_grip_points
from apex_ai import v5_grip_validation as validation
from apex_ai.v5_grip_observation import WINDOW_MS
from apex_ai.v5_control import SteeringController

BG='#09111d';SIDEBAR='#0d1b2b';PANEL='#132438';INSET='#0d1b2b';LINE='#294357'
TXT='#ecf5ff';MUTED='#a2b3c3';DIM='#7391a6';ACC='#58cde5';GREEN='#65deb7';ORANGE='#e6b76a'


MODEL_METRICS={'Grp':'Fallback lateral grip (g)','Dwf':'Inferred speed-dependent grip gain',
            'Trc':'Observed acceleration grip (G)','Ltr':'Load transfer / suspension balance',
            'Bal':'Power-on handling / yaw balance','Yst':'Yaw persistence / stability',
            'Pwr':'Observed peak engine power (watts)','Drg':'Coast deceleration vs speed²',
            'Shf':'Powertrain-learning completeness'}



def fit_picker_popup(box):
    """Allow long lap labels to use screen space beyond a narrow app window."""
    popup=box.tk.call('ttk::combobox::PopdownWindow',str(box))
    def resize(mapped):
        if mapped!=str(popup):return
        values=box.cget('values')
        font=tkfont.Font(root=box,font=box.cget('font'))
        wanted=max(box.winfo_width(),max((font.measure(str(v)) for v in values),default=0)+36)
        left=box.winfo_vrootx();available=box.winfo_vrootwidth()
        width=min(wanted,max(100,available-16))
        x=max(left+8,min(box.winfo_rootx(),left+available-width-8))
        height=int(box.tk.call('winfo','reqheight',popup))
        y=int(box.tk.call('winfo','rooty',popup))
        box.tk.call('wm','geometry',popup,f'{width}x{height}+{x}+{y}')
    callback=box.register(resize)
    box.tk.call('bind',popup,'<Map>',f'{callback} %W')


def local_time(value,*,seconds=False):
    if not value:return 'Not yet recorded'
    try:
        dt=datetime.fromisoformat(str(value).replace('Z','+00:00'))
        if dt.tzinfo:dt=dt.astimezone()
        clock=dt.strftime('%M:%S' if seconds else '%M')
        return f'{dt.month}/{dt.day}/{dt.year} {dt.hour%12 or 12}:{clock} {dt:%p}'
    except (TypeError,ValueError):return str(value)

def reference_lap_summary(selected,settings=None):
    if not selected:return 'No reference selected'
    path=Path(selected)
    if not path.is_file():return 'Selected reference lap is unavailable'
    try:
        meta=json.loads(path.with_suffix('.json').read_text(encoding='utf-8-sig'))
    except (OSError,ValueError):
        meta={}
    if not isinstance(meta,dict):meta={}
    details=[]
    track=meta.get('original_track_name') or meta.get('track_name')
    settings=settings or {}
    names=settings.get('track_names',{})
    track=names.get('track:'+str(meta.get('track_key')),names.get('lap:'+str(meta.get('id') or path.stem),track))
    if track:details.append(str(track))
    if meta.get('margin_reference_name'):details.append(meta['margin_reference_name'])
    if meta.get('lap_no') is not None:details.append(f"Lap {meta['lap_no']}")
    for value,format_value in (
        (meta.get('elapsed') or meta.get('elapsed_s'),lambda s:lap_time(round(s*1000))),
        (meta.get('distance_m'),lambda m:f'{m/1000:.2f} km'),
    ):
        try:
            if float(value)>0:details.append(format_value(float(value)))
        except (TypeError,ValueError,OverflowError):pass
    if meta.get('car_ordinal'):details.append(settings.get("vehicle_names",{}).get(str(meta["car_ordinal"]),f"Car #{meta['car_ordinal']}"))
    if meta.get('car_pi'):details.append(f"PI {meta['car_pi']}")
    return '  ·  '.join(details) or 'Reference selected · Lap details unavailable'


def grip_display_max_kmh(values):
    measured=max((float(speed)*3.6 for speed in values.get('grip_limit_observations',{})),default=0.)
    measured=max([measured,*(float(v)*3.6 for v in values.get('grip_curve',{})),
                  *(float(v)+10. for v in values.get('corner_grip_reduction_pct',{})),
                  *(float(v)+1. for v in values.get('corner_grip_1kmh_pct',{}))])
    observed=values.get('observed_max_speed_mps',0.)*3.6
    return max(10,10*math.ceil(max(measured,observed)/10)) if measured or observed else 220


class SortableTable(ttk.Treeview):
    def __init__(self,*args,**kwargs):
        super().__init__(*args,**kwargs)
        self.sort_column=None
        self.descending=False
        self.raw_values={}
        for column in self['columns']:
            self.heading(column,text=column,command=lambda col=column:self.sort_by(col))

    def insert(self,parent,index,iid=None,*,sort_values=None,**kwargs):
        row=super().insert(parent,index,iid,**kwargs)
        if sort_values:self.raw_values[row]=sort_values
        return row

    def delete(self,*items):
        super().delete(*items)
        for item in items:self.raw_values.pop(item,None)

    def sort_by(self,column):
        if self.sort_column:self.heading(self.sort_column,text=self.sort_column)
        self.descending=self.sort_column==column and not self.descending
        self.sort_column=column
        self.heading(column,text=column+(' ▼' if self.descending else ' ▲'))
        self.apply_sort()

    def apply_sort(self):
        column=self.sort_column
        if not column:return
        keyed=[]
        missing=[]
        for row in self.get_children():
            value=self.raw_values.get(row,{}).get(column,self.set(row,column))
            if value is None or str(value) in ('','—','Unknown','Unavailable','Not yet recorded'):
                missing.append(row)
                continue
            if column in ('Started','Timestamp','Recorded','Trained','Profile date'):
                try:value=datetime.fromisoformat(str(value).replace('Z','+00:00')).timestamp()
                except (ValueError,OverflowError,OSError):
                    missing.append(row)
                    continue
            text=str(value).replace(',','')
            try:key=(0,float(text))
            except ValueError:
                key=(1,tuple(float(part) if i%2 else part.casefold()
                             for i,part in enumerate(re.split(r'([+-]?\d+(?:\.\d+)?)',text))))
            keyed.append((key,row))
        ordered=[row for key,row in sorted(keyed,key=lambda item:item[0],reverse=self.descending)]
        self.set_children('',*ordered,*missing)


class ScrollBox(tk.Frame):
    def __init__(self,parent):
        super().__init__(parent,bg=BG)
        self.canvas=tk.Canvas(self,bg=BG,highlightthickness=0)
        sb=ttk.Scrollbar(self,orient='vertical',command=self.canvas.yview)
        self.canvas.configure(yscrollcommand=sb.set)
        sb.pack(side='right',fill='y');self.canvas.pack(side='left',fill='both',expand=True)
        self.inner=tk.Frame(self.canvas,bg=BG)
        self.window=self.canvas.create_window((0,0),window=self.inner,anchor='nw')
        self.inner.bind('<Configure>',lambda e:self.canvas.configure(scrollregion=self.canvas.bbox('all')))
        self.canvas.bind('<Configure>',lambda e:self.canvas.itemconfigure(self.window,width=e.width))
        self._wheel_remainder=0
        root=self.winfo_toplevel()
        tag=f'PageWheel-{id(self)}'
        root.bind_class(tag,'<MouseWheel>',self._scroll_page)
        def register(event):
            widget=event.widget
            if widget.winfo_toplevel()==root and tag not in widget.bindtags():
                widget.bindtags((tag,*widget.bindtags()))
        root.bind('<Map>',register,add='+')

    def _scroll_page(self,event):
        first,last=self.canvas.yview()
        if (event.delta>0 and first<=0) or (event.delta<0 and last>=1):
            self._wheel_remainder=0
            if isinstance(event.widget,(ttk.Treeview,tk.Text)):return
            return 'break'
        self._wheel_remainder+=event.delta
        steps=int(self._wheel_remainder/120)
        self._wheel_remainder-=steps*120
        if steps:self.canvas.yview_scroll(-steps,'units')
        return 'break'

class ApexStudio(tk.Tk):
    def __init__(self):
        super().__init__()
        from apex_ai.selectable_text import install
        install(self)
        self.title(f'APEX AI {VERSION} · Closed-Loop Motorsport Intelligence')
        self.configure(bg=BG);self.geometry('1280x835');self.minsize(980,650)
        try:self.iconbitmap(str(ROOT/'assets'/'apex.ico'))
        except tk.TclError:pass
        self.events=queue.Queue();self.backend=ApexBackend(self.enqueue)
        self.page='Drive';self._closed=False;self._busy=False
        self._history_read_lock=threading.Lock()
        self._learning_history_pending=False
        self._learning_history_requested=None
        self._pending_drive_toggle=False
        self._next_dashboard_refresh=0.
        self.selected_lap='';self.selected_vehicle='';self.selected_session=''
        self.track_map=None
        self.overlay=None
        self._recognizer=TrackRecognizer([])
        self._track_index_version=0
        self._recognition_tick=0
        self._style();self._shell();self.show('Drive')
        self.protocol('WM_DELETE_WINDOW',self._close)
        self.after(20,self._poll)
        self._display_stamp=0
        self.after(8,self._poll_frame)
        self._index_tracks()

    def enqueue(self,kind,value):
        if kind!='log':self.events.put((kind,value))
    def _style(self):
        st=ttk.Style(self)
        try:st.theme_use('clam')
        except tk.TclError:pass
        st.configure('A.Treeview',background=INSET,fieldbackground=INSET,foreground=TXT,
                     rowheight=34,relief='flat',font=('Segoe UI',10),borderwidth=0)
        st.configure('A.Treeview.Heading',background=PANEL,foreground=ACC,
                     font=('Segoe UI',9,'bold'),padding=10)
        st.map('A.Treeview',background=[('disabled',PANEL),('selected','#28526c')],
               foreground=[('disabled',DIM)])
        st.configure('A.Vertical.TScrollbar',background=PANEL,troughcolor=BG)
        st.configure('Horizontal.TProgressbar',troughcolor=INSET,background=ACC,thickness=14)
    def label(self,where,text,size=10,color=TXT,bold=False,wrap=None):
        return tk.Label(where,text=text,bg=where.cget('bg'),fg=color,justify='left',anchor='w',
                        font=('Segoe UI',size,'bold' if bold else 'normal'),wraplength=wrap or 0)
    def button(self,where,text,fn,primary=False):
        return tk.Button(where,text=text,command=fn,relief='flat',cursor='hand2',bd=0,
            bg=ACC if primary else '#294158',fg=BG if primary else TXT,
            activebackground='#80e3f0' if primary else '#36566e',
            font=('Segoe UI',10,'bold'),padx=16,pady=10)
    def panel(self,where,pad=18):
        border=tk.Frame(where,bg=LINE)
        inside=tk.Frame(border,bg=PANEL,padx=pad,pady=pad)
        inside.pack(fill='both',expand=True,padx=1,pady=1)
        return border,inside
    def heading(self,text,sub=''):
        self.label(self.body,text,18,bold=True).pack(anchor='w',pady=(18,3))
        if sub:self.label(self.body,sub,10,MUTED).pack(anchor='w',pady=(0,12))
    def _shell(self):
        side=tk.Frame(self,bg=SIDEBAR,width=230);side.pack(side='left',fill='y');side.pack_propagate(False)
        self.label(side,'A↗  A P E X',19,ACC,True).pack(anchor='w',padx=22,pady=(32,5))
        self.label(side,f'AI {VERSION}  /  MOTORSPORT',9,MUTED,True).pack(anchor='w',padx=22,pady=(0,42))
        self.nav={}
        for item in ('Drive','Vehicles','Tracks','Import / Export','Info'):
            b=tk.Button(side,text='   '+item,anchor='w',font=('Segoe UI',12,'bold'),relief='flat',bd=0,
                 bg=SIDEBAR,fg=MUTED,activebackground='#19354a',activeforeground=TXT,
                 padx=17,pady=17,command=lambda x=item:self.show(x))
            b.pack(fill='x',padx=10,pady=3);self.nav[item]=b
        self.status=tk.StringVar(value='APEX offline')
        self.label(side,'NO LEGACY DRIVING MODES',9,DIM,True).pack(side='bottom',anchor='w',padx=23,pady=(0,24))
        tk.Label(side,textvariable=self.status,bg=SIDEBAR,fg=GREEN,
                 font=('Segoe UI',10,'bold'),wraplength=185,justify='left').pack(side='bottom',anchor='w',padx=22,pady=(0,24))
        body=tk.Frame(self,bg=BG);body.pack(side='left',fill='both',expand=True)
        head=tk.Frame(body,bg=BG);head.pack(fill='x',padx=28,pady=(24,8))
        self.page_title=self.label(head,'Drive',25,bold=True);self.page_title.pack(side='left')
        self.scroll=ScrollBox(body);self.scroll.pack(fill='both',expand=True,padx=(28,18),pady=(4,12))
        self.drive_body=tk.Frame(self.scroll.inner,bg=BG)
        self.other_body=tk.Frame(self.scroll.inner,bg=BG)
    def show(self,page,track=None,*,comparison=None):
        if self._closed:return
        if self.page=='Drive' and page!='Drive':self._pause_history_replay()
        self.page=page;self.page_title.configure(text=page)
        for name,widget in self.nav.items():widget.configure(bg='#1a3a50' if name==page else SIDEBAR,fg=ACC if name==page else MUTED)
        for child in self.other_body.winfo_children():child.destroy()
        self.drive_body.pack_forget();self.other_body.pack_forget()
        self.body=self.drive_body if page=='Drive' else self.other_body
        self.body.pack(fill='x',pady=(0,40))
        self.scroll.canvas.yview_moveto(0)
        if page=='Drive':
            if self.track_map is None:self._drive()
            else:
                self.ref_text.set(reference_lap_summary(self.backend.settings.get('demonstration_file'),self.backend.settings))
                if self._map_mode.get()=='history':self._refresh_history_laps()
        elif page=='Vehicles' and comparison=='models':
            self.button(self.body,'Back to Vehicles',lambda:self.show('Vehicles')).pack(anchor='w',pady=6)
            self._compare_models()
        elif page=='Vehicles':self._vehicles()
        elif page=='Tracks':self._tracks(track)
        elif page=='Info':self._info()
        else:self._telemetry()

    def _info(self):
        from apex_ai.info import sections
        self.heading('App information',f'Alpha {VERSION} · Simplified Technical English')
        panel,inside=self.panel(self.body);panel.pack(fill='x',pady=8)
        text=tk.Text(inside,bg=PANEL,fg=TXT,font=('Segoe UI',11),wrap='word',
                     width=1,height=1,borderwidth=0,highlightthickness=0,
                     padx=4,pady=4,exportselection=False,cursor='xterm',
                     selectbackground='#294f78',selectforeground='white')
        text.pack(fill='x')
        text.tag_configure('heading',font=('Segoe UI',13,'bold'),foreground=ACC,spacing1=12,spacing3=8)
        for title,body in sections():
            text.insert('end',title+'\n','heading')
            text.insert('end',body+'\n\n')
        text.configure(state='disabled')
        def fit(event=None):
            if not text.winfo_exists() or text.winfo_width()<80:return
            lines=text.count('1.0','end','displaylines')
            height=max(1,(lines[0] if lines else 1)+1)
            if int(text.cget('height'))!=height:text.configure(height=height)
        text.bind('<Configure>',lambda e:text.after_idle(fit))
        text.bind('<Escape>',lambda e:(text.tag_remove('sel','1.0','end'),'break')[1])
        self._info_text=text
        tk.Frame(self.body,bg=BG,height=64).pack(fill='x')
    def _background(self,fn,on_done=None):
        if self._busy:return
        self._busy=True
        def work():
            try:self.enqueue('background_result',(on_done,fn(),None))
            except Exception as e:self.enqueue('background_result',(on_done,None,str(e)))
        threading.Thread(target=work,daemon=True,name='APEX-UI-Task').start()
    def _action(self,fn,refresh=False):
        def done(result):
            if result and isinstance(result,str):self.status.set(result)
            if refresh:self.show(self.page)
        self._background(fn,done)
    def _toggle_apex(self):
        if self.backend.driving():
            self.status.set(self.backend.stop_drive())
        elif self.backend.calibrating():
            self.backend.calibration_runner.stop()
            self.status.set('Stopping steering calibration')
        elif self._busy:
            self._pending_drive_toggle=not self._pending_drive_toggle
        else:
            self._engage_drive()

    def _engage_drive(self):
        if self._busy:return
        hwnd=None
        if sys.platform=='win32' and not (self.backend.calibrating() or self.backend.recording()):
            # Transfer focus on the GUI thread that received the engagement,
            # before reference loading and the controller subprocess startup.
            user32=ctypes.windll.user32
            user32.FindWindowW.restype=user32.GetForegroundWindow.restype=ctypes.c_void_p
            hwnd=user32.FindWindowW(None,'Forza Horizon 6')
            if hwnd:
                target=ctypes.c_void_p(hwnd)
                if user32.IsIconic(target):user32.ShowWindow(target,9)  # SW_RESTORE
                if user32.GetForegroundWindow()!=hwnd:user32.SetForegroundWindow(target)
        def start():
            message=self.backend.start_drive()
            # Activation across input queues completes asynchronously.
            focused=sys.platform!='win32' or bool(hwnd and user32.GetForegroundWindow()==hwnd)
            return message if focused else message+' · Switch to Forza to continue'
        self._action(start,True)

    def _drive(self):
        self.heading('Closed-loop driving')
        top,inside=self.panel(self.body);top.pack(fill='x',pady=8)
        self._slider_jobs={}
        self._slider_vars={}
        row=tk.Frame(inside,bg=PANEL);row.pack(fill='x')
        label='DISENGAGE APEX  ·  F8' if self.backend.driving() else 'ENGAGE APEX  ·  F8'
        self.drive_button=self.button(row,label,self._toggle_apex,True)
        self.drive_button.pack(side='left',padx=(0,12))
        label='Hide map · F7' if self.overlay and self.overlay.visible else 'Show map · F7'
        self.map_button=self.button(row,label,self._toggle_map)
        self.map_button.pack(side='left')
        self.button(row,'Move map',lambda:self._show_map(moving=True)).pack(side='left',padx=6)
        ref,ri=self.panel(self.body);ref.pack(fill='x',pady=8)
        self.label(ri,'ACTIVE REFERENCE LAP',10,ACC,True).pack(anchor='w')
        self.ref_text=tk.StringVar(value=reference_lap_summary(self.backend.settings.get('demonstration_file'),self.backend.settings))
        tk.Label(ri,textvariable=self.ref_text,bg=PANEL,fg=TXT,anchor='w',wraplength=720,justify='left',font=('Segoe UI',10)).pack(fill='x',pady=9)
        rr=tk.Frame(ri,bg=PANEL);rr.pack(fill='x')
        self.button(rr,'Change Track',self._choose_track).pack(side='left')
        self.button(rr,'Vehicles',lambda:self.show('Vehicles')).pack(side='left',padx=10)
        self.model_text=tk.StringVar(value='')
        tk.Label(rr,textvariable=self.model_text,bg=PANEL,fg=MUTED).pack(side='left')
        self._map_workspace()
        controls,inside=self.panel(self.body);controls.pack(fill='x',pady=8)
        self._control_slider(inside,'speed_adjustment_percent','Speed adjustment',-20,40)
        self._learning_switches={}
        button=self.button(inside,'',lambda:self._toggle_learning_option('mini_sector_speed_learning_enabled'))
        button.pack(anchor='w',pady=5)
        self._learning_switches['mini_sector_speed_learning_enabled']=(button,'Speed trials')
        button=self.button(inside,'',lambda:self._toggle_learning_option('pedal_correction_learning_enabled'))
        button.pack(anchor='w',pady=5)
        self._learning_switches['pedal_correction_learning_enabled']=(button,'Learn throttle / brake corrections')
        self._sync_learning_switches()
        self.button(inside,'Reset mini-sector speed learning',self._reset_mini_speed_learning).pack(anchor='w',pady=4)
        self.label(inside,'Speed trials OFF follows unadjusted reference speeds and pauses trials; saved percentages and timing memories are retained. The slider and saved trials resume when Speed trials is ON. Pedal corrections learn from clean reference-speed laps; learning pauses during speed trials. Turning pedal learning OFF keeps the corrections already learned.',
                   9,MUTED,wrap=760).pack(anchor='w',pady=(5,0))
        self._learning_panel()
        tools=tk.Frame(self.body,bg=BG)
        tools.pack(fill='x',pady=(8,0))
        self.button(tools,f'Steering calibration · {self.backend.hotkeys.calibration_key}',self._steering_calibration).pack(side='left')
        self.button(tools,'Change UDP Port',self._set_port).pack(side='left',padx=10)
        self.button(tools,'Apply code update',lambda:self._action(self.backend.apply_live_update)).pack(side='left')
        tk.Frame(self.body,bg=BG,height=64).pack(fill='x')

    def _reset_mini_speed_learning(self):
        if messagebox.askyesno('Reset mini-sector speed learning',
                              'Reset mini-sector speed trials and promoted speed baselines to the original reference speeds and speed slider setting?',parent=self):
            self._action(lambda:self.backend.save_setting('mini_sector_speed_reset',self.backend.settings.get('mini_sector_speed_reset',0)+1))

    def _toggle_learning_option(self,key):
        try:
            self.backend.save_setting(key,not self.backend.settings.get(key,True))
        except (OSError,ValueError) as exc:
            messagebox.showerror('Learning controls',str(exc),parent=self)
        self._sync_learning_switches()
        self._sync_learning_lock()

    def _sync_learning_switches(self):
        for key,(button,title) in self._learning_switches.items():
            enabled=self.backend.settings.get(key,True)
            button.configure(text=title+(' · ON' if enabled else ' · OFF'),
                             bg=ACC if enabled else '#294158',fg=BG if enabled else TXT)
        slider=getattr(self,'_speed_trial_slider',None)
        if slider is not None and slider.winfo_exists():
            active=self.backend.settings.get('mini_sector_speed_learning_enabled',False)
            slider.configure(state='normal' if active else 'disabled')
            percent=self._slider_vars['speed_adjustment_percent'].get()
            self._speed_trial_reading.configure(text=(f'{percent:+.1f}% · {100+percent:.1f}% of planned speed'
                if active else f'{percent:+.1f}% saved · tracking reference at 100%'))

    def _control_slider(self,parent,key,title,minimum,maximum):
        header=tk.Frame(parent,bg=PANEL);header.pack(fill='x',pady=(8,0))
        self.label(header,title,11,TXT,True).pack(side='left')
        reading=self.label(header,'',10,ACC);reading.pack(side='right')
        value=tk.DoubleVar(value=self.backend.settings[key])
        self._slider_vars[key]=value
        def describe(percent):
            return f'{percent:+.1f}% · {100+percent:.1f}% of planned speed'
        def changed(raw):
            percent=round(float(raw),1)
            reading.configure(text=describe(percent))
            job=self._slider_jobs.pop(key,None)
            if job is not None:self.after_cancel(job)
            if percent!=self.backend.settings[key]:
                self._slider_jobs[key]=self.after(150,lambda:self._save_slider(key))
        reading.configure(text=describe(value.get()))
        slider=tk.Scale(parent,from_=minimum,to=maximum,resolution=.1,tickinterval=10,orient='horizontal',
                 showvalue=False,variable=value,command=changed,bg=PANEL,fg=TXT,troughcolor=INSET,
                 highlightthickness=0,sliderlength=24,takefocus=True)
        slider.pack(fill='x')
        if key=='speed_adjustment_percent':
            self._speed_trial_slider=slider;self._speed_trial_reading=reading

    def _save_slider(self,key):
        self._slider_jobs.pop(key,None)
        try:self.backend.save_setting(key,self._slider_vars[key].get())
        except (OSError,ValueError) as exc:
            self._slider_vars[key].set(self.backend.settings[key])
            self.status.set(f'Could not save driving settings: {exc}')
        self._sync_learning_lock()

    def _steering_calibration(self):
        window=getattr(self,'_calibration_window',None)
        if window is not None and window.winfo_exists():
            window.lift()
            return
        from apex_ai.steering_calibration_window import SteeringCalibrationWindow
        self._calibration_window=SteeringCalibrationWindow(self)

    def _toggle_steering_calibration(self):
        try:self.status.set(self.backend.toggle_calibration())
        except (OSError,ValueError,RuntimeError) as exc:
            self.status.set(str(exc))

    def _map_workspace(self):
        panel,inside=self.panel(self.body,pad=12)
        panel.pack(fill='x',pady=(9,8))
        tabs=tk.Frame(inside,bg=PANEL);tabs.pack(fill='x',pady=(0,7))
        self._map_mode=tk.StringVar(value='live')
        self._map_panes={}
        self._history_map=None
        self._refresh_history_laps=None
        for mode,title in (('live','Real-time circuit map · Rivals'),('history','Lap history and comparison')):
            tk.Radiobutton(tabs,text=title,variable=self._map_mode,value=mode,indicatoron=False,
                           command=self._switch_map_mode,takefocus=True,relief='flat',bd=0,
                           bg=PANEL,fg=TXT,selectcolor='#205067',activebackground='#28526c',
                           activeforeground=TXT,padx=9,pady=4,font=('Segoe UI',10,'bold')).pack(side='left',padx=(0,3))
            self._map_panes[mode]=tk.Frame(inside,bg=PANEL)
        live=self._map_panes['live']
        self.track_map=TrackMapView(live)
        self.track_map.pack(fill='x',expand=True)
        self.label(live,'Zoom in on a mini-sector, then click the margin beside its number to edit it.',9,MUTED,wrap=800).pack(anchor='w',pady=(7,0))
        live.pack(fill='x')

    def _switch_map_mode(self):
        mode=self._map_mode.get()
        for pane in self._map_panes.values():pane.pack_forget()
        self._map_panes[mode].pack(fill='x')
        if mode=='history':
            if self._history_map is None:self._compare_laps(self._map_panes[mode])
            self._refresh_history_laps()
        else:
            self._pause_history_replay()
            self.track_map.redraw()

    def _pause_history_replay(self):
        dashboard=self._history_map
        if dashboard is not None and dashboard._replay_timer is not None:
            dashboard._stop_replay()
            dashboard._replay_button.configure(text='Resume replay')

    def _learning_panel(self):
        panel,inside=self.panel(self.body,pad=12);panel.pack(fill='x',pady=6)
        self._learning_inside=None
        self.label(inside,'SPEED TRACKING AND TRIALS',10,ACC,True).pack(anchor='w')
        self.label(inside,'First match the reference with learned throttle and brake corrections. Speed trials are separate and keep mini, sector and complete-lap memories.',
                   10,MUTED,wrap=680).pack(anchor='w',pady=4)
        self._mini_speed_status=self.label(inside,'Waiting for comparable mini-sector timings',10,MUTED,wrap=680)
        self._mini_speed_status.configure(height=2,anchor='w',justify='left')
        self._mini_speed_status.pack(fill='x')
        self._pedal_learning_status=self.label(inside,'Pedal corrections: waiting for a complete clean reference-speed lap',10,MUTED,wrap=680)
        self._pedal_learning_status.pack(fill='x',pady=4)
        self._code_update_status=self.label(inside,'Live code updates: ready on the next drive',9,MUTED,wrap=680)
        self._code_update_status.pack(anchor='w')

    def _sync_learning_lock(self):
        inside=getattr(self,'_learning_inside',None)
        if inside is None or not inside.winfo_exists():return
        locked=False
        if locked==self._learning_lock_state:return
        self._learning_lock_state=locked
        tag='VehicleLearningLock'
        def block(event):
            if self._learning_lock_state:return 'break'
        for sequence in ('<ButtonPress>','<ButtonRelease>','<KeyPress>','<KeyRelease>'):
            self.bind_class(tag,sequence,block)
        def visit(widget):
            for child in widget.winfo_children():
                yield child
                yield from visit(child)
        for widget in visit(inside):
            if widget not in self._learning_widget_states:
                options={}
                for key in ('foreground','state','takefocus'):
                    if key in widget.keys():options[key]=widget.cget(key)
                self._learning_widget_states[widget]=options
                widget.bindtags((tag,*widget.bindtags()))
            original=self._learning_widget_states[widget]
            if isinstance(widget,ttk.Widget):
                widget.state(['disabled'] if locked else ['!disabled'])
            elif 'state' in original:
                widget.configure(state='disabled' if locked else original['state'])
            if 'foreground' in original:
                widget.configure(foreground=DIM if locked else original['foreground'])
            if 'takefocus' in original:
                widget.configure(takefocus=False if locked else original['takefocus'])
        if locked and self.focus_get() in self._learning_widget_states:
            self.focus_set()

    def _read_learning_history(self):
        folder=self._learning_folder
        try:session_stamp=(folder/'learning_history'/'session.json').stat().st_mtime_ns
        except OSError:session_stamp=None
        token=(self._learning_key,self._learning_revision,session_stamp)
        self._learning_history_requested=(token,folder,self._learning_revision)
        self._start_history_read()

    def _start_history_read(self):
        if self._learning_history_pending or self._learning_history_requested is None:return
        token,folder,revision=self._learning_history_requested
        self._learning_history_pending=True
        def read():
            try:
                entries=self._vehicle_history_entries(folder,revision) if revision else []
                entries=[entry for entry in entries if isinstance(entry.get('changes'),list) and
                    (entry.get('event')=='lap_no_changes' or entry.get('grip_trial_failure')
                     or entry.get('grip_curve_locked') or any(
                        significant_change(row[2],row[3]) for row in entry['changes']))]
                self.enqueue('learning_history_result',(token,entries,None))
            except Exception as error:
                self.enqueue('learning_history_result',(token,[],str(error)))
        threading.Thread(target=read,daemon=True,name='APEX-UI-History').start()

    def _render_learning_history(self,entries):
        table=self._history_table
        selected=table.selection()
        previous_first=getattr(self,'_latest_event_id',None)
        table.delete(*table.get_children())
        self._event_details.clear()
        for event in reversed(getattr(self,'_speed_trial_events',())):
            row='speed-trial-'+str(event['sequence'])
            if 'minis' in event:
                where=' → '.join(map(str,event['minis']))
                vector=', '.join(f'M{m} {v:+.2f}' for m,v in zip(event['minis'],event['offsets_kmh']))+' km/h'
                member=event.get('changed_mini')
                change=(f"M{member} {event['offsets_kmh'][event['minis'].index(member)]:+.2f} km/h"
                        if member in event['minis'] else 'Saved plan')
                if event.get('kind')=='grip_rebased':change='Rebased offsets'
                if event.get('phase'):
                    change=f"M{member} {event['phase']} {event['trial_request_kmh']:.1f} km/h"
                    vector=change
                brief=event['message']
                detail=f"Lap {event['lap']}: {brief}. Sequence mini-sectors {where}. Adjustments: {vector}. This trial adjusts planned speed; vehicle parameters learn separately."
                if event.get('sequence_ms') is not None:detail+=f" Sequence time {event['sequence_ms']/1000.:.6f} s."
                if event.get('delta_ms') is not None:detail+=f" Change {event['delta_ms']:+.3f} ms."
                for phase,point in event.get('observed',{}).items():
                    values=[point.get(k) for k in ('requested_kmh','target_kmh','achieved_kmh')]
                    detail+='\n'+phase.title()+' requested / target / actual: '+' / '.join(
                        f'{value:.1f}' if value is not None else '—' for value in values)+' km/h'
                whole=event.get('kind') in ('settled','grip_rebased')
                table.insert('','end',iid=row,sort_values={'Timestamp':event['utc']},
                    values=(local_time(event['utc'],seconds=True),'Whole track' if whole else where,
                            'Grip + speed rebase' if event.get('kind')=='grip_rebased' else 'Sequence speed trial',change,brief))
                self._event_details[row]='Connected-sequence speed tuning\n'+detail
                continue
            change=f"+{event['offset_kmh']:.2f} km/h"
            brief=event['message']
            average=event.get('average_kmh')
            detail=(f"Lap {event['lap']}: {brief}. Speed-plan increase {change}; "
                    f"saved plan +{event['best_offset_kmh']:.2f} km/h; next step {event['step_kmh']:.2f} km/h. "
                    'Measured vehicle grip is unchanged.')
            if average is not None:detail+=f" Lap average {average:.2f} km/h ({event['seconds']:.3f} s)."
            table.insert('','end',iid=row,sort_values={'Timestamp':event['utc']},
                values=(local_time(event['utc'],seconds=True),'Whole lap','Speed-plan trial',change,brief))
            self._event_details[row]='Lap-average speed tuning\n'+detail
        for entry in entries:
            rev=entry['revision'];saved=entry['saved']
            for i,(where,title,change,brief,detail) in enumerate(event_rows(entry)):
                row=f'{rev}-{i}'
                table.insert('','end',iid=row,sort_values={'Timestamp':saved},
                             values=(local_time(saved,seconds=True),where,title,change,brief))
                self._event_details[row]=f'{title} · {change}\n{detail}'
        self._fit_history_columns(table)
        first=next(iter(self._event_details),None)
        table.apply_sort()
        keep=[row for row in selected if table.exists(row)]
        if first and (not keep or keep==[previous_first]):keep=[first]
        table.selection_set(keep)
        if keep:table.focus(keep[0])
        self._latest_event_id=first
        self._describe_learning_event()

    def _describe_learning_event(self,event=None):
        table=self._history_table
        selection=table.selection()
        row=table.focus() if table.focus() in selection else next(iter(selection),None)
        text=self._event_details.get(row)
        if text is None:
            if self._event_details:text='Select an event to see its telemetry evidence.'
            elif self._learning_revision:text='No reportable changes recorded yet.'
            else:text='No vehicle measurements recorded yet.'
        self._event_text.configure(state='normal')
        self._event_text.delete('1.0','end');self._event_text.insert('1.0',text)
        self._event_text.configure(state='disabled')

    def _update_learning(self,live):
        pedal=live.get('pedal_correction_learning')
        if pedal:
            mode='Learning' if pedal.get('enabled') else 'Paused'
            caption=f"Pedal corrections {mode} · {pedal['passes']} clean passes · revision {pedal['revision']}"
            stats=pedal.get('speed_error') or {}
            if stats:
                caption+=f"\nLast clean lap L{stats['lap']} · Avg |speed error| {stats['mean_abs_kmh']:.2f} km/h · Max {stats['max_abs_kmh']:.2f} km/h"
                caption+=f"\n95% within {stats['p95_abs_kmh']:.2f} km/h · {stats['within_2_kmh_pct']:.1f}% within ±2 km/h · Bias {stats['bias_kmh']:+.2f} km/h"
            elif pedal.get('mean_error_kmh') is not None:caption+=f" · Avg |speed error| {pedal['mean_error_kmh']:.2f} km/h"
            caption+='\n'+pedal['last_update']
            if self._pedal_learning_status.cget('text')!=caption:self._pedal_learning_status.configure(text=caption)
        code=live.get('code_update')
        if code:
            caption=f"Code {code['version']} · {code['state']}"
            if code.get('error'):caption+=' · '+code['error']
            if self._code_update_status.cget('text')!=caption:self._code_update_status.configure(text=caption)
        learning=live.get('mini_sector_speed_learning')
        if learning:
            active=learning.get('active')
            trials=learning.get('trials')
            if not learning.get('enabled'):caption='Speed trials OFF · matching reference speeds · saved trial memories retained'
            elif learning.get('scoring')=='timing_first':
                testing=sum(s['phase']=='trial' for s in learning['states'])
                caption=f"Testing {testing} minis · Time first · {learning['timing_tolerance_ms']} ms tolerance"
                if learning.get('hold_laps')==0:caption+=' · no hold laps'
                elif learning['phase']=='validation':caption+=' · validating combined settings'
                elif learning['phase']=='holding':caption+=' · holding fastest settings before retry'
                benchmark=learning.get('benchmark')
                if benchmark:caption+=f" · best {benchmark['total_ms']/1000.:.3f} s"
                if learning.get('promoted_speed_lap_ms'):
                    caption+=f" · speed baseline {learning['promoted_speed_lap_ms']/1000.:.3f} s"
                    if live.get('speed_profile_activation_pending'):caption+=' · queued for start/finish'
                    elif learning.get('promotion_check_remaining'):caption+=' · checking speeds during trials'
            elif learning.get('schema',0)>=6:
                states=learning['states']
                testing=sum(s['phase'] in ('trial','recovering') for s in states)
                holding=sum(s['phase'] in ('holding','approach hold','lower limit') for s in states)
                waiting=sum(s['phase'] in ('baseline','awaiting evidence') for s in states)
                capped=sum(s['phase']=='upper limit' for s in states)
                caption=f"Testing {testing} minis · Holding {holding} · Measuring {waiting} · {learning['line_limit_m']:.2f} m limit"
                caption+=f" · retry after {learning['retry_clean_passes']} clean pass"
                if capped:caption+=f' · At speed maximum {capped}'
            elif trials:
                minis=[i for trial in trials for i in trial['minis']]
                preview=', '.join(str(i+1) for i in minis[:10])
                if len(minis)>10:preview+='…'
                action='Validating' if learning.get('phase')=='validation' else 'Testing'
                caption=f"{action} {len(minis)} minis · {preview} · downstream rejection at 25 ms"
                if any(t.get('warmup') for t in trials):caption+=' · settling start/finish carry'
            elif active:
                i=active['mini'];caption=f"Testing Mini {i+1} · speed {learning['percents'][i]:+.1f}% · downstream rejection at 25 ms"
                if active.get('warmup'):caption+=' · settling start/finish carry'
            else:caption='Holding accepted percentages; waiting for a comparable clean section'
            memory=(learning.get('trial_memory') or {}).get('all_time',{})
            recovery=sum(s.get('collision_cap') is not None for s in learning.get('states',()))
            if recovery:caption+=f' · Collision recovery {recovery} minis · retry after 3 clean passes'
            if memory:
                caption+=f" · Memory {len(memory.get('minis',{}))} minis / {len(memory.get('sectors',{}))} sectors / {int(bool(memory.get('lap')))} lap"
            if self._mini_speed_status.cget('text')!=caption:self._mini_speed_status.configure(text=caption)

    def _sync_map_button(self):
        button=getattr(self,'map_button',None)
        if button is not None and button.winfo_exists():
            label='Hide map · F7' if self.overlay and self.overlay.visible else 'Show map · F7'
            if button.cget('text')!=label:button.configure(text=label)

    def _toggle_map(self):
        if self.overlay and self.overlay.visible:
            self.overlay.hide_map()
            self.backend.enable_manual_session(False)
            self.track_map.manual_clock=None
            self.track_map._refresh_lap()
            self._sync_map_button()
        else:self._show_map()

    def _show_map(self,moving=False):
        if not self.backend.manual_session_enabled:self._recognizer=TrackRecognizer(self._recognizer.tracks)
        if self.overlay is None:
            self.overlay=MapOverlay(self,self.backend.settings.get('map_overlay_position'),
                                    lambda pos:self.backend.save_setting('map_overlay_position',pos))
        self.backend.enable_manual_session(True)
        self.overlay.sync(self.track_map,manual=not self.backend.driving())
        self.overlay.show_map(moving)
        self._sync_map_button()
        if moving:self.status.set('Drag the map, then release to lock its position.')

    def _set_port(self):
        from tkinter.simpledialog import askinteger
        port=askinteger('Forza Data Out','UDP port',initialvalue=self.backend.settings['telemetry_port'],minvalue=1,maxvalue=65535,parent=self)
        if port is not None:self._action(lambda:self.backend.save_setting('telemetry_port',port))
    def _vehicle_name(self,ordinal):
        return self.backend.settings['vehicle_names'].get(str(ordinal),f'Car #{ordinal}')

    def _telemetry_car_label(self,key):
        match=re.fullmatch(r'car_(\d+)_pi_(\d+)(?:_dt_(\d+))?',str(key))
        if not match:return str(key or 'Unknown')
        ordinal,pi,drive=match.groups()
        name=self.backend.settings['vehicle_names'].get(ordinal)
        drivetrain={'0':'FWD','1':'RWD','2':'AWD'}.get(drive,f'Drivetrain {drive}' if drive else 'Drivetrain unknown')
        details=f'Car #{ordinal} · PI {pi} · {drivetrain}'
        return f'{name} · {details}' if name else details

    def _rename(self,setting,keys,current,title):
        name=simpledialog.askstring(title,'Display name',initialvalue=current,parent=self)
        if name is None or not name.strip():return
        names=dict(self.backend.settings[setting])
        names.update(dict.fromkeys(keys,name.strip()))
        self.backend.save_setting(setting,names)
        if setting=='track_names':self._index_tracks()
        self.show(self.page)

    def _choose_track(self):
        self._background(lambda:reference_tracks(self.backend.lap_list(),self.backend.settings['track_names']),self._track_picker)

    def _index_tracks(self):
        self._track_index_version+=1
        version=self._track_index_version
        def read():
            try:tracks=reference_tracks(self.backend.lap_list(),self.backend.settings['track_names'])
            except (OSError,ValueError) as exc:
                self.enqueue('log',f'Track recognition: {exc}')
                return
            self.enqueue('track_index',(version,tracks))
        threading.Thread(target=read,daemon=True,name='APEX-Track-Index').start()

    def _recognize_track(self,stamp,frame):
        if self._busy or stamp-self._recognition_tick<80_000_000:return
        self._recognition_tick=stamp
        track=self._recognizer.observe((frame.pos_x,frame.pos_y,frame.pos_z))
        if track is None:return
        path=preferred_reference(track,self.backend.settings)
        if not path or Path(path)==Path(self.backend.settings.get('demonstration_file') or '.'):return
        try:self.backend.set_reference(path,automatic=True)
        except (OSError,ValueError,RuntimeError) as exc:
            self.status.set(f'Track recognition: {exc}')
            return
        self.ref_text.set(reference_lap_summary(path,self.backend.settings))
        self.status.set(f"Track recognized · {track['name']}")
        self._refresh_drive_map(None)

    def _track_picker(self,tracks):
        if not tracks:
            messagebox.showinfo('Reference Laps','Record a completed Reference Lap first.',parent=self);return
        win=tk.Toplevel(self);win.title('Change Track');win.geometry('670x380');win.configure(bg=BG)
        table=self._tree(win,('Track','Start / finish (X, Y, Z)','Reference laps'),(185,290,110),multiple=False)
        selected=self.backend.settings.get('demonstration_file')
        preferred=0
        nearby=[]
        car=self.track_map._car
        for i,track in enumerate(tracks):
            route=track['route']
            start='Unavailable'
            if route is not None:
                x,y,z=route[0]
                start=f'{x:,.1f}   {y:,.1f}   {z:,.1f}'
                if car and (car[0]-x)**2+(car[1]-z)**2<=25**2:nearby.append(i)
            table.insert('','end',iid=str(i),values=(track['name'],start,len(track['laps'])))
            if selected and any(Path(lap['path'])==Path(selected) for lap in track['laps']):preferred=i
        table.selection_set(str(nearby[0] if len(nearby)==1 else preferred))
        def choose(event=None):
            selection=table.selection()
            if not selection:return
            track=tracks[int(selection[0])]
            win.destroy()
            self._choose_reference(track)
        table.bind('<Double-1>',lambda e:choose() if table.identify_row(e.y) else None);table.bind('<Return>',choose)
        self._picker_buttons(win,'Choose Reference Lap',choose,'Back to Drive',win.destroy)

    def _choose_reference(self,track):
        options=track['laps']
        win=tk.Toplevel(self);win.title(f"Choose Reference Lap · {track['name']}");win.geometry('740x445');win.configure(bg=BG)
        table=self._tree(win,('Recorded','Vehicle','Duration','Reference line'),(190,100,95,310),multiple=False)
        for i,lap in enumerate(options):table.insert('','end',iid=str(i),sort_values={'Recorded':lap['created'],'Duration':lap['duration_s']},values=(local_time(lap['created']),f"{self._vehicle_name(lap['car'])} · PI {lap['pi']}",f"{lap['duration_s']:.1f} s",lap['meta'].get('margin_reference_name',lap['id'])))
        def choose(event=None):
            sel=table.selection()
            if not sel:return
            lap=options[int(sel[0])]
            def apply():
                self.backend.set_reference(lap['path'])
            self._action(apply,True);win.destroy()
        table.bind('<Double-1>',lambda e:choose() if table.identify_row(e.y) else None);table.bind('<Return>',choose)
        def back():
            win.destroy()
            self._choose_track()
        self._picker_buttons(win,'Use Selected Reference',choose,'Back to Tracks',back)
        def anna():
            selected=table.selection()
            if not selected:return
            lap=options[int(selected[0])]
            car=(lap['car'],lap['pi'],lap['meta'].get('drivetrain'))
            if not messagebox.askyesno('Reset vehicle from reference',
                    f"Initialize {self._vehicle_name(car[0])} · PI {car[1]} from this reference lap?\n\n"
                    'Confirm this reference uses the same build and tune. '
                    'This replaces current unsaved vehicle learning. Named saves remain available.',
                    parent=win,default=messagebox.NO):return
            try:
                self.backend.set_reference(lap['path'],reset=True)
            except (OSError,ValueError,RuntimeError) as exc:
                messagebox.showerror('Reference baseline',str(exc),parent=win)
                return
            self.ref_text.set(reference_lap_summary(lap['path'],self.backend.settings))
            self._refresh_vehicle_profile()
            win.destroy()
        def menu(event):
            row=table.identify_row(event.y)
            if not row:return
            if row not in table.selection():table.selection_set(row)
            popup=tk.Menu(win,tearoff=False)
            popup.add_command(label='Use selected reference',command=choose)
            popup.add_command(label='Reset vehicle from reference…',command=anna)
            try:popup.tk_popup(event.x_root,event.y_root)
            finally:popup.grab_release()
        table.bind('<Button-3>',menu)

    def _picker_footer(self,win):
        first=win.pack_slaves()[0]
        row=tk.Frame(win,bg=BG)
        row.pack(side='bottom',before=first,pady=8)
        return row

    def _picker_buttons(self,win,label,choose,back_label,back):
        row=self._picker_footer(win)
        self.button(row,back_label,back).pack(side='left',padx=5)
        self.button(row,label,choose,True).pack(side='left',padx=5)
    def _tree(self,where,columns,widths,*,multiple=True,horizontal=False):
        wrap=tk.Frame(where,bg=PANEL);wrap.pack(fill='both',expand=True,pady=10)
        tree=SortableTable(wrap,columns=columns,show='headings',style='A.Treeview',selectmode='extended' if multiple else 'browse')
        for col,width in zip(columns,widths):
            tree.column(col,width=width,minwidth=width if horizontal else 20,anchor='w',stretch=True)
        if horizontal:
            x=ttk.Scrollbar(wrap,orient='horizontal',command=tree.xview)
            tree.configure(xscrollcommand=x.set);x.pack(side='bottom',fill='x')
        y=ttk.Scrollbar(wrap,orient='vertical',command=tree.yview)
        tree.configure(yscrollcommand=y.set);y.pack(side='right',fill='y');tree.pack(side='left',fill='both',expand=True)
        if multiple:self._selection_shortcuts(tree)
        return tree

    def _fit_history_columns(self,table):
        font=tkfont.Font(self,font=ttk.Style(self).lookup('A.Treeview','font'))
        rows=[table.item(row,'values') for row in table.get_children()]
        for i,column in enumerate(table['columns']):
            width=max([int(table.column(column,'minwidth')),font.measure(column)+24]
                      +[font.measure(str(row[i]))+24 for row in rows])
            table.column(column,width=width,minwidth=width)

    def _bind_delete(self,table,action):
        def delete_selected(event=None):
            selected=table.selection()
            if selected:action([int(i) for i in selected])
            return 'break'
        table.bind('<Delete>',delete_selected)
        return delete_selected

    def _selection_shortcuts(self,table):
        def select_all(event):
            table.selection_set(table.get_children())
            return 'break'
        def clear_selection(event):
            table.selection_remove(table.selection())
            return 'break'
        def extend_to_edge(event):
            items=table.get_children()
            if not items:return 'break'
            anchor=table.focus() or items[0]
            index=items.index(anchor)
            selected=items[:index+1] if event.keysym=='Home' else items[index:]
            table.selection_set(selected)
            table.see(selected[0] if event.keysym=='Home' else selected[-1])
            return 'break'
        table.bind('<Control-a>',select_all)
        table.bind('<Escape>',clear_selection)
        table.bind('<Shift-Home>',extend_to_edge)
        table.bind('<Shift-End>',extend_to_edge)
    def _vehicles(self):
        self.button(self.body,'Compare Vehicles',lambda:self.show('Vehicles',comparison='models')).pack(anchor='w',pady=6)
        self.heading('Vehicle Learning','Saved telemetry estimates for each car ID, performance index and drivetrain.')
        models=self.backend.vehicle_list();self.vehicle_rows=models
        if models:
            self.vehicle_table=self._tree(self.body,('Vehicle','Car ID','PI','Drivetrain','Revision','Updated'),(200,85,65,90,80,180))
            for i,m in enumerate(models):
                updated=m.get('learning_updated') or m.get('trained_at')
                self.vehicle_table.insert('','end',iid=str(i),sort_values={'Updated':updated},values=(self._vehicle_name(m['ordinal']),m['ordinal'],m.get('pi'),
                    {0:'FWD',1:'RWD',2:'AWD'}.get(m.get('drivetrain'),'Unknown'),
                    m.get('learning_revision',0),local_time(updated)))
            self.vehicle_table.bind('<<TreeviewSelect>>',self._select_vehicle)
            def delete_cars(indices):
                cars=dict.fromkeys(models[i]['ordinal'] for i in indices)
                self._delete_vehicles([(car,None) for car in cars])
            delete_selected=self._bind_delete(self.vehicle_table,delete_cars)
            def vehicle_menu(event):
                row=self.vehicle_table.identify_row(event.y)
                if not row:return
                if row not in self.vehicle_table.selection():self.vehicle_table.selection_set(row)
                ordinals=list(dict.fromkeys(models[int(i)]['ordinal'] for i in self.vehicle_table.selection()))
                menu=tk.Menu(self.vehicle_table,tearoff=False)
                if len(ordinals)==1:menu.add_command(label='Rename vehicle…',command=rename_vehicle)
                if len(self.vehicle_table.selection())==1:
                    profile=models[int(row)]
                    menu.add_command(label='Refresh learned values',command=lambda:self._draw_profile(profile))
                    menu.add_command(label='Saved baseline history and notes…',command=lambda:self._show_baseline_history(profile))
                menu.add_command(label='Delete vehicle…' if len(ordinals)==1 else f'Delete {len(ordinals)} vehicles…',accelerator='Del',command=delete_selected)
                try:menu.tk_popup(event.x_root,event.y_root)
                finally:menu.grab_release()
            self.vehicle_table.bind('<Button-3>',vehicle_menu)
            self.vehicle_table.configure(height=min(7,max(3,len(models))))
            self.vehicle_table.selection_set('0')
            def rename_vehicle():
                selected=self.vehicle_table.selection()
                if selected:
                    car=models[int(selected[0])]['ordinal']
                    self._rename('vehicle_names',[str(car)],self._vehicle_name(car),'Rename Vehicle')
        else:self.label(self.body,'No vehicles yet. Record a lap to see its vehicle configuration.',11,MUTED).pack(anchor='w',pady=14)
        self.detail_frame=tk.Frame(self.body,bg=BG);self.detail_frame.pack(fill='x',pady=8)
        if models:self._draw_profile(models[0])
        else:
            self._ensure_vehicle_profile_frames()
            self._draw_reference_profile()
            self._draw_vehicle_grip(None)
    def _compare_laps(self,parent):
        groups=[]
        panel,inside=self.panel(parent);panel.pack(fill='x',pady=8)
        boxes=[]
        for label in ('Track','Lap','Reference lap'):
            row=tk.Frame(inside,bg=PANEL);row.pack(fill='x',pady=2)
            row.columnconfigure(1,weight=1)
            self.label(row,label,10,TXT,True).grid(row=0,column=0,sticky='w',padx=(0,10))
            box=ttk.Combobox(row,state='readonly',width=1)
            box.grid(row=0,column=1,sticky='ew');boxes.append(box)
            fit_picker_popup(box)
        track,lap_picker,reference_picker=boxes
        notice=self.label(inside,'',10,MUTED,wrap=680)
        dashboard=TrackMapView(parent,historical=True)
        self._history_map=dashboard
        rows=[]
        reference_rows=[]
        display_key=None
        def lap_label(r):
            return f"{r['kind']} {r['meta'].get('margin_reference_name',r['meta'].get('lap_no',r['id']))} · {self._vehicle_name(r['car'])} · {local_time(r['created'])} · {lap_time(round(r['duration_s']*1000))}"
        def select_lap(event=None):
            if lap_picker.current()<0:return
            selected=rows[lap_picker.current()]
            used=selected['meta'].get('reference_id')
            if selected['kind']=='Reference Lap':used=selected['id']
            reference_rows[:]=sorted(rows,key=lambda r:r['id']!=used)
            reference_picker.configure(values=[('★ ' if r['id']==used else '')+lap_label(r) for r in reference_rows])
            default=next((i for i,r in enumerate(reference_rows) if r['id']==used),
                         next((i for i,r in enumerate(reference_rows) if r['path']==self.backend.settings.get('demonstration_file')),0))
            reference_picker.current(default)
            render()
        def render(event=None):
            nonlocal display_key
            if min(lap_picker.current(),reference_picker.current())<0:return
            selected=rows[lap_picker.current()]
            reference=reference_rows[reference_picker.current()]
            requested=(reference['path'],selected['path'])
            if display_key==requested:return
            try:dashboard.show_saved_laps(reference['path'],selected)
            except (OSError,ValueError,KeyError) as exc:
                display_key=None
                dashboard.pack_forget()
                notice.configure(text=f'Recorded lap unavailable · {exc}')
                notice.pack(anchor='w')
                return
            display_key=requested
            notice.pack_forget()
            dashboard.pack(fill='x',expand=True)
        def select_track(event=None):
            previous=rows[lap_picker.current()]['id'] if 0<=lap_picker.current()<len(rows) else None
            rows[:]=[r for r in groups[track.current()]['laps'] if r['complete']]
            lap_picker.configure(values=[lap_label(r) for r in rows])
            lap_picker.current(next((i for i,r in enumerate(rows) if r['id']==previous),0))
            select_lap()
        def refresh():
            nonlocal display_key
            previous=groups[track.current()]['name'] if groups and track.current()>=0 else None
            groups[:]=[g for g in self._library_tracks() if any(r['complete'] for r in g['laps'])]
            track.configure(values=[g['name'] for g in groups])
            if groups:
                track.current(next((i for i,g in enumerate(groups) if g['name']==previous),0))
                select_track()
            else:
                for box in boxes:box.set('');box.configure(values=())
                rows.clear();display_key=None
                self._pause_history_replay();dashboard.pack_forget()
                notice.configure(text='No completed laps available')
                notice.pack(anchor='w')
        self._refresh_history_laps=refresh
        track.bind('<<ComboboxSelected>>',select_track)
        lap_picker.bind('<<ComboboxSelected>>',select_lap)
        reference_picker.bind('<<ComboboxSelected>>',render)

    def _compare_models(self):
        self.heading('Vehicle Learning Comparison','Compare saved baselines or learned revisions. Change is comparison minus baseline.')
        cars=list(dict.fromkeys(m['ordinal'] for m in self.backend.vehicle_list() if m.get('generation') or m.get('has_history') or m.get('learning_revision')))
        if not cars:
            self.label(self.body,'No saved baselines or learned revisions yet.',11,MUTED).pack(anchor='w')
            return
        panel,inside=self.panel(self.body);panel.pack(fill='x',pady=8)
        def selector(title):
            row=tk.Frame(inside,bg=PANEL);row.pack(fill='x',pady=4)
            self.label(row,title,10,TXT,True).pack(side='left')
            box=ttk.Combobox(row,state='readonly',width=55)
            box.pack(side='right')
            return box
        car=selector('Vehicle')
        baseline=selector('Baseline revision')
        comparison=selector('Comparison revision')
        notes=tk.Frame(inside,bg=PANEL);notes.pack(fill='x',pady=8)
        note_labels=[]
        for i,title in enumerate(('Baseline note','Comparison note')):
            notes.columnconfigure(i,weight=1,uniform='notes')
            self.label(notes,title,10,ACC,True).grid(row=0,column=i,sticky='w',padx=5)
            label=self.label(notes,'',10,TXT,wrap=280)
            label.grid(row=1,column=i,sticky='nw',padx=5)
            note_labels.append(label)
        car['values']=[self._vehicle_name(c) if self._vehicle_name(c)==f'Car #{c}'
                       else f'{self._vehicle_name(c)} (#{c})' for c in cars]
        table=self._profile_table(self.body,('Model value','Baseline','Comparison','Change'),[],(300,120,120,125))
        table.configure(height=17)
        history=[]
        def render(event=None):
            table.delete(*table.get_children())
            for box,label in zip((baseline,comparison),note_labels):
                idx=box.current()
                label.configure(text=(history[idx]['note'] or 'No note') if idx>=0 else '—')
            if min(baseline.current(),comparison.current())<0:
                table.insert('','end',values=('Choose two saved baselines or learned revisions','','',''))
                return
            first,second=history[baseline.current()],history[comparison.current()]
            def add(label,a,b):
                numeric=isinstance(a,(int,float)) and isinstance(b,(int,float))
                delta=b-a if numeric else None
                difference='—' if delta is None else f'{delta:+,.2f}'
                first=f'{a:,.2f}' if isinstance(a,(int,float)) else (a if a is not None else '—')
                second=f'{b:,.2f}' if isinstance(b,(int,float)) else (b if b is not None else '—')
                table.insert('','end',sort_values={'Baseline':a,'Comparison':b,'Change':delta},
                             values=(label,first,second,difference))
            av,bv=first.get('values',{}),second.get('values',{})
            am=measurements(first);bm=measurements(second)
            for label in dict.fromkeys([*am,*bm]):
                if label in ('Acceleration grip','Legacy grip curve increase'):continue
                unit=am.get(label,bm.get(label))[0]
                add(f'{label} ({unit})',am.get(label,('',None))[1],bm.get(label,('',None))[1])
            for key in ('Dwf','Lag'):
                add(MODEL_METRICS[key],av.get(key),bv.get(key))
            table.apply_sort()
        def select_car(event=None):
            ordinal=cars[car.current()]
            history[:]=vehicle_history(ordinal)
            learned={}
            for path in (DATA/'sessions').glob(f'*/vehicle_models/car_{ordinal}_pi_*/limits_*.json'):
                try:
                    profile=json.loads(path.read_bytes())
                    revision=profile['learning_revision']
                    learned[(profile['key'],revision)]={**profile,
                        'configuration':profile['key'].split('_pi_')[1],
                        'trained_at':profile.get('learning_updated'),
                        'note':f"Online telemetry revision {revision}"}
                except (OSError,ValueError,KeyError):continue
            for current in self.backend.vehicle_list():
                if current['ordinal']==ordinal and current.get('learning_revision'):
                    profile=load_profile(ordinal,current['pi'],current['drivetrain'])
                    learned[(profile['key'],profile['learning_revision'])]={**profile,
                        'configuration':profile['key'].split('_pi_')[1],
                        'trained_at':profile.get('learning_updated'),
                        'note':f"Online telemetry revision {profile['learning_revision']}"}
            history[:0]=sorted(learned.values(),key=lambda p:p.get('trained_at') or '',reverse=True)
            names=[]
            for entry in history:
                pi,_,dt=entry['configuration'].partition('_dt_')
                drive={'0':'FWD','1':'RWD','2':'AWD'}.get(dt,dt)
                revision=entry.get('learning_revision')
                source=f'Learned revision {revision}' if revision else 'Saved baseline'
                names.append(f"{source} · PI {pi} {drive} · {local_time(entry.get('trained_at'))}")
            for box in (baseline,comparison):
                box.set('');box.configure(values=names)
            if names:baseline.current(1 if len(names)>1 else 0)
            if len(names)>1:comparison.current(0)
            render()
        car.bind('<<ComboboxSelected>>',select_car)
        for box in (baseline,comparison):box.bind('<<ComboboxSelected>>',render)
        car.current(0);select_car()

    def _refresh_vehicle_profile(self):
        table=getattr(self,'vehicle_table',None)
        if not table or not table.winfo_exists() or len(table.selection())!=1:return
        now=time.monotonic()
        if now<getattr(self,'_vehicle_next_check',0.):return
        self._vehicle_next_check=now+1.
        row=table.selection()[0]
        profile=self.vehicle_rows[int(row)]
        folder=vehicle_dir(profile['ordinal'],profile['pi'],profile.get('drivetrain'))
        try:stamp=((folder/'online_limits.json').stat().st_mtime_ns,
                   (folder/'grip_discovery.json').stat().st_mtime_ns if (folder/'grip_discovery.json').exists() else None)
        except OSError:stamp=None
        if getattr(self,'_vehicle_profile_stamp',None)==(profile['key'],stamp,self._selected_reference_stamp()):return
        position=self.scroll.canvas.yview()[0]
        self._draw_profile(profile)
        current=load_profile(profile['ordinal'],profile['pi'],profile.get('drivetrain'))
        values=list(table.item(row,'values'))
        values[-2:]=[current.get('learning_revision',0),local_time(current.get('learning_updated') or current.get('trained_at'))]
        table.item(row,values=values)
        self.after_idle(lambda:self.scroll.canvas.yview_moveto(position) if self.page=='Vehicles' else None)

    def _select_vehicle(self,_event=None):
        sel=self.vehicle_table.selection()
        if len(sel)==1:
            self._draw_profile(self.vehicle_rows[int(sel[0])])
        else:
            for child in self.detail_frame.winfo_children():child.destroy()
            if sel:self.label(self.detail_frame,f'{len(sel)} configurations selected',11,TXT).pack(anchor='w')
    def _refresh_value_details(self,p):
        self._vehicle_profile_stamp=None
        self._vehicle_next_check=0.
        self._refresh_vehicle_profile()
        self._learning_stamp=None

    def _save_vehicle_values(self,p):
        name=simpledialog.askstring('Save learned values','Name these vehicle values:',parent=self)
        if name is None:return
        try:self.backend.save_vehicle_values((p['ordinal'],p['pi'],p['drivetrain']),name)
        except (OSError,ValueError,RuntimeError) as exc:
            messagebox.showerror('Save learned values',str(exc),parent=self)
            return
        self.status.set(f'Saved vehicle values · {name.strip()}')
        self._refresh_value_details(p)

    def _reset_vehicle_values(self,p):
        if self.backend.driving() or self.backend.calibrating():
            messagebox.showinfo('Reset learned values','Disengage Apex and finish steering calibration before resetting learned values.',parent=self)
            return
        drive={0:'FWD',1:'RWD',2:'AWD'}[p['drivetrain']]
        car=(p['ordinal'],p['pi'],p['drivetrain'])
        reset_target='the selected reference baseline' if self.backend.anna_reference_for(car) else 'its PI and drivetrain defaults'
        target=f"{self._vehicle_name(p['ordinal'])} · Car ID {p['ordinal']} · PI {p['pi']} · {drive}"
        prompt=(f'Are you sure?\n\nDelete all current learned values, recorded learning samples and learning history for {target}? '
                f'This also clears this car configuration’s all-time sector and mini-sector records on every track, and resets the working vehicle to {reset_target}. '
                'Named saves remain available to load.')
        if not messagebox.askyesno('Reset learned values',prompt,parent=self,default='no',icon='warning'):return
        try:self.backend.reset_vehicle_values((p['ordinal'],p['pi'],p['drivetrain']))
        except (OSError,ValueError,RuntimeError) as exc:
            messagebox.showerror('Reset learned values',str(exc),parent=self)
            return
        self.status.set('Vehicle learning reset to '+reset_target)
        self._refresh_value_details(p)

    def _saved_vehicle_values(self,parent,p):
        car=(p['ordinal'],p['pi'],p['drivetrain'])
        rows=saved_values(car)
        self.label(parent,'SAVED VALUES',10,ACC,True).pack(anchor='w',pady=(10,4))
        if not rows:
            self.label(parent,'Save learned values to create a named calibration.',10,MUTED).pack(anchor='w')
            return
        table=self._profile_table(parent,('Name','Saved'),[(r['name'],local_time(r['saved'])) for r in rows],(310,220))
        def selected():
            return [rows[int(i)] for i in table.selection()]
        def load(event=None):
            choices=selected()
            if len(choices)!=1:return
            entry=choices[0]
            if not messagebox.askyesno('Load saved values',f"Load “{entry['name']}” and replace the current working values for this vehicle?",parent=self,default='no'):return
            try:self.backend.load_vehicle_values(car,entry['id'])
            except (OSError,ValueError,RuntimeError) as exc:
                messagebox.showerror('Load saved values',str(exc),parent=self)
                return
            self.status.set(f"Loaded vehicle values · {entry['name']}")
            self._refresh_value_details(p)
        def rename():
            choices=selected()
            if len(choices)!=1:return
            entry=choices[0]
            name=simpledialog.askstring('Rename saved values','Name:',initialvalue=entry['name'],parent=self)
            if name is None:return
            try:rename_values(car,entry['id'],name)
            except (OSError,ValueError) as exc:messagebox.showerror('Rename saved values',str(exc),parent=self)
            self._refresh_value_details(p)
        def remove(indices):
            entries=[rows[i] for i in indices]
            if not messagebox.askyesno('Delete saved values',
                f'Are you sure?\n\n{len(entries)} named vehicle calibration(s) will be permanently deleted.',
                parent=self,default='no',icon='warning'):return
            try:delete_values(car,[r['id'] for r in entries])
            except (OSError,ValueError) as exc:messagebox.showerror('Delete saved values',str(exc),parent=self)
            self._refresh_value_details(p)
        delete_selected=self._bind_delete(table,remove)
        def menu(popup,row):
            one=len(table.selection())==1
            popup.add_command(label='Load saved values',command=load,state='normal' if one else 'disabled')
            popup.add_command(label='Rename…',command=rename,state='normal' if one else 'disabled')
            popup.add_separator()
            popup.add_command(label='Delete saved values…',accelerator='Del',command=delete_selected,
                              state='normal' if table.selection() else 'disabled')
        self._library_menu(table,menu)
        table.bind('<Double-1>',load)
    def _delete_vehicles(self,targets):
        ordinal,entry=targets[0]
        if self._busy or self.backend.driving():
            messagebox.showinfo('Vehicle models','Finish the current operation before deleting a model.',parent=self)
            return
        name=self._vehicle_name(ordinal)
        if entry is None:
            title='Delete vehicle'
            target=f'1 vehicle ({name}) and all its saved models and notes will be permanently deleted. Recorded laps will be kept.'
        else:
            title='Delete saved model'
            pi,_,dt=entry['configuration'].partition('_dt_')
            config=f'PI {pi} '+{'0':'FWD','1':'RWD','2':'AWD'}.get(dt,dt)
            target=f"1 saved model ({name}, {config.strip()}, {local_time(entry.get('trained_at'))}) and its note will be permanently deleted."
            target+=' Deleting the active saved model also removes its saved vehicle profile.'
        if len(targets)>1:
            target=(f'{len(targets)} vehicles and all their saved models and notes will be permanently deleted. Recorded laps will be kept.'
                    if entry is None else f'{len(targets)} saved models of {name} and their notes will be permanently deleted, including any selected active model.')
        if not messagebox.askyesno(title,'Are you sure?\n\n'+target,parent=self,default='no',icon='warning'):return
        try:
            for ordinal,entry in targets:
                delete_vehicle_models(ordinal,entry)
                if entry is None:
                    settings=self.backend.settings
                    self.backend.save_setting('deleted_vehicle_ids',sorted(set(settings['deleted_vehicle_ids'])|{ordinal}))
                    self.backend.save_setting('vehicle_names',{k:v for k,v in settings['vehicle_names'].items() if k!=str(ordinal)})
                    if settings['vehicle_model'] and settings['vehicle_model'][0]==ordinal:
                        self.backend.save_setting('vehicle_model',None)
        except (OSError,ValueError) as exc:
            messagebox.showerror(title,str(exc),parent=self)
        self.show('Vehicles')
    def _draw_saved_baselines(self,p,parent):
        panel,inner=self.panel(parent);panel.pack(fill='x')
        self.label(inner,'SAVED BASELINE HISTORY',11,ACC,True).pack(anchor='w')
        history=vehicle_history(p['ordinal'])
        if history:
            table=self._tree(inner,('Saved model','Configuration','Saved','Laps'),(100,145,250,65))
            table.configure(height=min(5,len(history)))
            for i,entry in enumerate(history):
                pi,_,dt=entry['configuration'].partition('_dt_')
                config=f'PI {pi} '+{'0':'FWD','1':'RWD','2':'AWD'}.get(dt,'')
                table.insert('','end',iid=str(i),sort_values={'Saved':entry.get('trained_at')},values=('Baseline',config,local_time(entry.get('trained_at')),entry.get('laps','—')))
            details=self.label(inner,'',10,TXT,wrap=775)
            details.pack(anchor='w',pady=(0,12))
            def describe(event=None):
                selection=table.selection()
                if len(selection)!=1:
                    details.configure(text=f'{len(selection)} saved models selected' if selection else '')
                    return
                entry=history[int(selection[0])]
                previous=entry['previous_values']
                values=entry.get('values',{})
                changes=[f'{k} {previous[k]} → {v}' if k in previous else f'{k} {v}'
                         for k,v in values.items() if previous.get(k)!=v]
                changes.extend(k for k in entry.get('changes',[]) if k not in values)
                details.configure(text='  ·  '.join(changes) or 'Recorded estimates match the preceding saved model.')
            table.bind('<<TreeviewSelect>>',describe)
            note_label=self.label(inner,'',10,TXT,wrap=775)
            note_label.pack(anchor='w',pady=(0,8))
            def show_note(event=None):
                selection=table.selection()
                if len(selection)==1:
                    note=history[int(selection[0])]['note']
                    note_label.configure(text=note or 'Right-click a saved model to add a tune or parts note.')
                else:note_label.configure(text='')
            table.bind('<<TreeviewSelect>>',show_note,add='+')
            def edit_note(entry):
                win=tk.Toplevel(self);win.title('Saved model note')
                win.transient(self);win.grab_set()
                editor=tk.Text(win,width=56,height=7,wrap='word',font=('Segoe UI',11))
                editor.pack(fill='both',expand=True);editor.insert('1.0',entry['note']);editor.focus_set()
                def save(event=None):
                    value=editor.get('1.0','end-1c').strip()
                    try:save_generation_note(p['ordinal'],entry,value)
                    except OSError as exc:
                        messagebox.showerror('Saved model note',str(exc),parent=win)
                        return 'break'
                    entry['note']=value
                    show_note();win.destroy()
                    return 'break'
                self._picker_buttons(win,'Save Note',save,'Cancel',win.destroy)
                win.bind('<Control-Return>',save)
                win.bind('<Escape>',lambda event:win.destroy())
            delete_selected=self._bind_delete(table,lambda indices:self._delete_vehicles([(p['ordinal'],history[i]) for i in indices]))
            def note_menu(event):
                row=table.identify_row(event.y)
                if not row:return
                if row not in table.selection():table.selection_set(row)
                entries=[history[int(i)] for i in table.selection()]
                entry=history[int(row)]
                menu=tk.Menu(table,tearoff=False)
                if len(entries)==1:menu.add_command(label='Edit note' if entry['note'] else 'Add note',command=lambda:edit_note(entry))
                menu.add_separator()
                menu.add_command(label='Delete saved model…' if len(entries)==1 else f'Delete {len(entries)} saved models…',accelerator='Del',command=delete_selected)
                try:menu.tk_popup(event.x_root,event.y_root)
                finally:menu.grab_release()
            table.bind('<Button-3>',note_menu)
            current=next((i for i,e in enumerate(history) if 'car_'+str(p['ordinal'])+'_pi_'+e['configuration']==p['key']),0)
            table.selection_set(str(current));table.see(str(current));describe();show_note()
        else:self.label(inner,'No saved models yet.',10,MUTED).pack(anchor='w',pady=8)

    def _profile_table(self,parent,columns,rows,widths,*,horizontal=False,fit_columns=True):
        table=self._tree(parent,columns,widths,horizontal=horizontal)
        table.configure(height=max(1,min(6,len(rows))))
        for i,row in enumerate(rows):table.insert('','end',iid=str(i),values=row)
        if horizontal and fit_columns:self._fit_history_columns(table)
        def copy(event=None):
            selected=set(table.selection())
            lines=['\t'.join(map(str,table.item(i,'values'))) for i in table.get_children() if i in selected]
            if lines:
                self.clipboard_clear();self.clipboard_append('\n'.join(lines))
            return 'break'
        table.bind('<Control-c>',copy)
        def menu(popup,row):
            popup.add_command(label='Copy selected rows',accelerator='Ctrl+C',command=copy,
                              state='normal' if table.selection() else 'disabled')
            popup.add_command(label='Select all',accelerator='Ctrl+A',
                              command=lambda:table.selection_set(table.get_children()))
            popup.add_command(label='Clear selection',accelerator='Esc',
                              command=lambda:table.selection_remove(table.selection()))
        self._library_menu(table,menu)
        return table

    def _show_baseline_history(self,p):
        win=tk.Toplevel(self);win.title('Saved baseline history');win.geometry('900x650')
        win.configure(bg=BG)
        self.button(win,'Back to Vehicles',win.destroy).pack(anchor='w',padx=12,pady=8)
        scroll=ScrollBox(win);scroll.pack(fill='both',expand=True)
        self._draw_saved_baselines(p,scroll.inner)
        tk.Frame(scroll.inner,bg=BG,height=64).pack(fill='x')
        win.bind('<Escape>',lambda event:win.destroy())

    def _draw_profile(self,p):
        if p.get('drivetrain') in (0,1,2):
            p=load_profile(p['ordinal'],p['pi'],p['drivetrain'])
        self._ensure_vehicle_profile_frames()
        self._draw_reference_profile()
        for child in self._vehicle_working_frame.winfo_children():child.destroy()
        folder=vehicle_dir(p['ordinal'],p['pi'],p.get('drivetrain'))
        try:doc=read_limits(folder,p['key'])
        except (OSError,ValueError):doc={}
        try:stamp=((folder/'online_limits.json').stat().st_mtime_ns,
                   (folder/'grip_discovery.json').stat().st_mtime_ns if (folder/'grip_discovery.json').exists() else None)
        except OSError:stamp=None
        self._vehicle_profile_stamp=(p['key'],stamp,self._selected_reference_stamp())
        p=driving_profile(p,(getattr(self,'_vehicle_reference_profile',None) or {}).get('values',{}).get('anna_baseline',{}))
        values=p.get('values',{})
        evidence=doc.get('observations',{})
        pending=doc.get('candidates',{})
        estimates=doc.get('capacity_estimates',{})
        def number(value):
            return f'{value:,.2f}' if isinstance(value,(int,float)) else '—'
        baseline=doc.get('learning_baseline') or {}
        baseline_values=baseline.get('values') or {}
        baseline_shift=baseline.get('shift') or {}
        anna=values.get('anna_baseline') or {}
        def support(signal):
            count=len(evidence.get(signal,()))
            if count:return f'Live · {count} observations'
            kind,_,bucket=signal.partition('/')
            if kind=='power':
                if bucket in doc.get('powertrain_samples',{}).get('power_w_by_rpm',{}):return 'Live RPM sample'
                if bucket in baseline_shift.get('power_w_by_rpm',{}):return 'Reference RPM sample' if anna else 'Saved RPM sample'
            if kind=='ratio' and bucket in baseline_shift.get('rpm_per_mps_by_gear',{}):
                return 'Reference measurement' if anna else 'Saved calibration'
            if signal in anna.get('measured',()):return 'Reference measurement'
            if signal in anna.get('provisional',()) or p.get('reset_to_defaults'):return 'Provisional default'
            return 'Saved calibration' if signal in values else 'Unmeasured'
        def panel(title):
            outer,inner=self.panel(self._vehicle_working_frame,pad=14);outer.pack(fill='x',pady=5)
            self.label(inner,title,12,ACC,True).pack(anchor='w')
            return inner
        selected_values=(getattr(self,'_vehicle_reference_profile',None) or {}).get('values',{})
        selected_shift=(getattr(self,'_vehicle_reference_profile',None) or {}).get('shift',{})
        inner=panel('Working vehicle · '+self._vehicle_name(p['ordinal']))
        drive={0:'FWD',1:'RWD',2:'AWD'}.get(p.get('drivetrain'),'Unknown drivetrain')
        self.label(inner,f"Car ID {p['ordinal']} · PI {p['pi']} · {drive} · Historical revision {p.get('learning_revision',0)}",
                   11,TXT,True).pack(anchor='w',pady=6)
        self.label(inner,f"≈{p.get('learning_windows',0)*WINDOW_MS/60_000:,.1f} min of AI telemetry observed · Updated {local_time(p.get('learning_updated'))}",
                   10,MUTED).pack(anchor='w')
        self.label(inner,'Driving parameters are derived from the reference lap. Apex laps do not update vehicle parameters.',
                   10,MUTED,wrap=760).pack(anchor='w',pady=5)
        if p.get('drivetrain') in (0,1,2):
            controls=tk.Frame(inner,bg=PANEL);controls.pack(fill='x',pady=6)
            self.button(controls,'Save vehicle data…',lambda:self._save_vehicle_values(p)).pack(side='left')
            self.button(controls,'Reset saved vehicle data…',lambda:self._reset_vehicle_values(p)).pack(side='left',padx=8)
            self._saved_vehicle_values(inner,p)

        inner=panel('Reference baseline')
        descriptor=selected_values.get('anna_baseline',{})
        reference=self.backend.settings.get('demonstration_file')
        if anna:
            self.label(inner,f"Initial vehicle calibration · {anna['lap_time_s']:.3f} s reference",
                       10,TXT).pack(anchor='w')
        matched=descriptor.get('vehicle')==p['key']
        if descriptor:
            source=descriptor['vehicle'].replace('car_','Car ').replace('_pi_',' · PI ').replace('_dt_',' · drivetrain ')
            self.label(inner,f"Selected reference · {descriptor['lap_time_s']:.3f} s · {source}",
                       10,TXT).pack(anchor='w',pady=4)
            mode='Recorded reference speeds · vehicle grip and speed adjustment' if matched else 'Vehicle grip and reference track geometry'
            self.label(inner,'Speed planner · '+mode,10,ACC,wrap=760).pack(anchor='w')
        elif reference:
            self.label(inner,'Reference baseline unavailable',10,MUTED).pack(anchor='w')
        else:self.label(inner,'Choose a reference lap to view the track baseline.',10,MUTED).pack(anchor='w')
        if reference:
            self.button(inner,'Validate rebuilt speed plan',
                        lambda:self._reconstruct_reference_speed(reference)).pack(anchor='w',pady=6)
        provisional=[]
        for key in anna.get('provisional',()):
            if key!='Pwr':continue
            if evidence.get(key):continue
            if key=='rev limiter' and (p.get('shift',{}).get('confirmed_limiter_rpm')
                                      or p.get('shift',{}).get('observed_upper_rpm')):continue
            if key=='grip' and values.get('grip_limit_observations'):continue
            provisional.append(MODEL_METRICS.get(key,key))
        if provisional:self.label(inner,'Provisional estimates · '+', '.join(provisional),10,MUTED,wrap=760).pack(anchor='w',pady=5)
        enabled=self.backend.settings.get('vehicle_learning_enabled',True)
        self.label(inner,'Vehicle parameter learning during Apex laps · Removed',10,TXT).pack(anchor='w')

        self._draw_vehicle_grip(p)
        inner=panel('Throttle and traction control')
        self.label(inner,'Throttle demand corrects persistent underspeed. Driven-wheel traction control and front-axle understeer detection govern delivery.',
                   10,MUTED,wrap=760).pack(anchor='w',pady=5)
        self._profile_table(inner,('Control','State'),[
            ('Driven-wheel feedback','AWD slip allowance' if p.get('drivetrain')==2 else 'Rear-wheel feedback' if p.get('drivetrain')==1 else 'Front-wheel feedback'),
            ('Speed-error correction','Bounded accumulation while tracking the line'),
            ('Understeer lift','Lift while average front slip exceeds 0.90 and average rear slip is below 1.00.'),
            ('Correction reset','Braking, wheelspin or telemetry interruption')],(230,480))
        inner=panel('Shifting · reference gear speed ranges')
        source=descriptor if matched else anna
        self._draw_reference_shifting(inner,p,source,selected_shift if matched else {})

        inner=panel('Historical vehicle changes')
        self.label(inner,'Previously recorded changes only. No new vehicle learning is collected during Apex laps.',10,MUTED,wrap=760).pack(anchor='w',pady=5)
        entries=self._vehicle_history_entries(folder,p.get('learning_revision',0))
        rows=[];details={}
        for entry in entries:
            for where,title,change,brief,detail in event_rows(entry):
                details[str(len(rows))]=f'{title} · {change}\n{detail}'
                sector=entry.get('context',{}).get('completed_main_sector')
                rows.append((entry['revision'],local_time(entry['saved'],seconds=True),
                             sector if sector else '—',where,title,change,brief))
        table=self._profile_table(inner,('Revision','Saved','Main sector','Mini-sector','Measurement','Change','Update summary'),
                                  rows,(80,170,90,110,220,150,350),horizontal=True)
        description=tk.Text(inner,width=1,height=6,wrap='word',bg=INSET,fg=TXT,relief='flat',
                            padx=8,pady=8,font=('Segoe UI',10))
        description.pack(fill='x')
        def describe(event=None):
            selected=table.selection()
            text='\n\n'.join(details.get(i,'') for i in selected) if selected else 'Select a revision measurement to see its telemetry and reasoning.'
            description.configure(state='normal');description.delete('1.0','end')
            description.insert('1.0',text);description.configure(state='disabled')
        table.bind('<<TreeviewSelect>>',describe)
        describe()
        tk.Frame(self._vehicle_working_frame,bg=BG,height=64).pack(fill='x')

    def _ensure_vehicle_profile_frames(self):
        if not getattr(self,'_vehicle_working_frame',None) or not self._vehicle_working_frame.winfo_exists():
            self._vehicle_grip_frame=tk.Frame(self.detail_frame,bg=BG)
            self._vehicle_grip_frame.pack(fill='x')
            self._vehicle_reference_frame=tk.Frame(self.detail_frame,bg=BG)
            self._vehicle_reference_frame.pack(fill='x')
            self._vehicle_working_frame=tk.Frame(self.detail_frame,bg=BG)
            self._vehicle_working_frame.pack(fill='x')
            self._vehicle_reference_stamp=None

    def _selected_reference_stamp(self):
        reference=self.backend.settings.get('demonstration_file')
        if not reference:return None
        path=Path(reference)
        try:return (str(path.resolve()),path.stat().st_mtime_ns,path.stat().st_size,
                    path.with_suffix('.json').stat().st_mtime_ns)
        except OSError:return (str(path),None)

    def _draw_reference_profile(self):
        stamp=self._selected_reference_stamp()
        if self._vehicle_reference_stamp==stamp and self._vehicle_reference_frame.winfo_children():return
        self._vehicle_reference_stamp=None
        self._vehicle_reference_profile=None
        self._vehicle_reference_samples=()
        for child in self._vehicle_reference_frame.winfo_children():child.destroy()
        def panel(title):
            outer,inner=self.panel(self._vehicle_reference_frame,pad=14);outer.pack(fill='x',pady=5)
            self.label(inner,title,12,ACC,True).pack(anchor='w')
            return inner
        inner=panel('Selected reference lap · recorded observations')
        if not stamp:
            self.label(inner,'Choose a reference lap to view its recorded graphs and values.',10,MUTED).pack(anchor='w')
            return
        from apex_ai.v5_anna_baseline import reference_profile,reference_frames
        try:
            profile=reference_profile(stamp[0]);frames=reference_frames(stamp[0])
        except (OSError,ValueError,KeyError,TypeError) as error:
            self.label(inner,'Reference observations unavailable · '+str(error),10,ORANGE,wrap=760).pack(anchor='w')
            return
        self._vehicle_reference_profile=profile
        self._vehicle_reference_samples=frames
        self._vehicle_reference_stamp=stamp
        values=profile['values'];shift=profile['shift'];descriptor=values['anna_baseline']
        surface=descriptor['steering_grip']
        drive={0:'FWD',1:'RWD',2:'AWD'}.get(profile['drivetrain'],'Unknown drivetrain')
        self.label(inner,f"{self._vehicle_name(profile['ordinal'])} · Car ID {profile['ordinal']} · "
                   f"PI {profile['pi']} · {drive} · {descriptor['lap_time_s']:.3f} s",
                   11,TXT,True).pack(anchor='w',pady=6)
        self.label(inner,Path(stamp[0]).name,10,MUTED,wrap=760).pack(anchor='w')
        self.label(inner,f"{len(frames):,} recorded frames · source car measurements stay visible for every selected vehicle.",
                   10,MUTED,wrap=760).pack(anchor='w',pady=5)
        self.button(inner,'View all reference frames…',lambda:self._show_reference_frames(frames,descriptor)).pack(anchor='w',pady=6)
        def number(value):return f'{value:,.2f}' if isinstance(value,(int,float)) else '—'
        stats=[
            ('Speed range',f"{min(f['speed_kmh'] for f in frames):.2f}–{max(f['speed_kmh'] for f in frames):.2f}",'km/h'),
            ('Peak lateral acceleration',number(max(abs(f['lateral_g']) for f in frames)),'g'),
            ('Peak acceleration',number(max(0.,max(f['longitudinal_g'] for f in frames))),'g'),
            ('Peak deceleration',number(max(0.,max(-f['longitudinal_g'] for f in frames))),'g'),
            ('Peak recorded power',number(max(f['power_w'] for f in frames)/745.699872),'hp'),
            ('Peak recorded torque',number(max(f['torque_nm'] for f in frames)/1.355817948),'lb-ft'),
            ('Highest recorded RPM',number(max(f['rpm'] for f in frames)),'RPM'),
            ('Rev limiter','Not established by this lap','')]
        self._profile_table(inner,('Recorded value','Observation','Units'),stats,(240,280,100))
        inner=panel('Reference speed and pedal trace')
        self._draw_reference_plot(inner,'Recorded speed through the lap',
            [('Speed',ACC,[(f['time_s'],f['speed_kmh'],f) for f in frames])],
            'Lap time (s)','Speed (km/h)',trace=True)
        self._draw_reference_plot(inner,'Recorded throttle and brake',
            [('Throttle',GREEN,[(f['time_s'],f['throttle']*100,f) for f in frames]),
             ('Brake',ORANGE,[(f['time_s'],f['brake']*100,f) for f in frames])],
            'Lap time (s)','Pedal (%)',trace=True)
        inner=panel('Accepted reference grip measurements')
        rows=[(round(float(speed)*3.6),number(point['observed_g']),point.get('windows',0))
              for speed,point in sorted(descriptor.get('grip_values',{}).get('grip_curve',{}).items(),key=lambda pair:float(pair[0]))]
        self._profile_table(inner,('Speed km/h','Reference baseline g','Accepted windows'),rows,(140,180,170))
        self.label(inner,'Recorded acceleration describes what the reference achieved. The baseline curve uses accepted load observations; it does not prove the tyre limit.',
                   10,MUTED,wrap=760).pack(anchor='w',pady=5)
        from apex_ai.v5_reference_grip_graphs import longitudinal_graph
        for braking,title,color,pedal in ((True,'Braking grip',ORANGE,'Full-brake'),
                                          (False,'Acceleration grip',GREEN,'Full-throttle')):
            graph=longitudinal_graph(frames,braking=braking)
            inner=panel('Reference '+title.lower()+' by speed')
            self._draw_reference_plot(inner,title,
                [('Recorded frames',MUTED,graph['points']),(pedal+' peaks',color,graph['peaks'])],
                'Speed (km/h)','Deceleration (g)' if braking else 'Acceleration (g)',
                curves=[('Quadratic best fit',TXT,graph['curve'])] if graph['curve'] else [])
            fit=f"Quadratic fit · R² {graph['r2']:.2f}" if graph['curve'] else 'Not enough full-pedal speed ranges for a quadratic fit'
            self.label(inner,f"Selected reference only · {len(graph['points']):,} frames · {len(graph['peaks'])} full-pedal speed ranges · {fit}.",
                       10,MUTED,wrap=760).pack(anchor='w',pady=5)
            self.label(inner,'Display only. Fit uses the highest full-pedal observation in each 10 km/h range, within recorded coverage.'
                       +('' if braking else ' Acceleration includes power, gearing and traction effects.'),
                       10,MUTED,wrap=760).pack(anchor='w',pady=5)
        inner=panel('Reference steering and tyre response')
        self._draw_steering_grip(inner,surface)
        self._draw_reference_plot(inner,'Every-frame speed and steering input · colour shows lateral g',
            [('Input',ACC,[(f['speed_kmh'],f['steering_input']*100,f) for f in frames])],
            'Speed (km/h)','Steering input (%)',colour_g=True)
        self._draw_reference_plot(inner,'Every-frame steering input and observed rotation',
            [('Yaw rate',ACC,[(f['steering_input']*100,f['yaw_rate'],f) for f in frames])],
            'Steering input (%)','Yaw rate (rad/s)',colour_g=True)
        self._draw_reference_plot(inner,'Front and rear lateral slip against achieved lateral g',
            [(title,color,[(abs(f[key]),abs(f['lateral_g']),f) for f in frames if f.get(key) is not None])
             for title,color,key in (('Front',ACC,'front_slip_angle'),('Rear',ORANGE,'rear_slip_angle'))],
            'Axle-mean lateral slip (normalized magnitude)','Lateral g')
        rows=[(c['speed_kmh'],f"{c['steering_percent']:+d}",number(c['max_lateral_g']),
               number(c['p95_lateral_g']),number(c['mean_lateral_g']),c['frames'],
               number(c.get('peak_front_slip_angle')),number(c.get('peak_rear_slip_angle')),
               number(c['peak_brake_percent']),number(c['peak_time_s']))
              for c in surface['cells']]
        self._profile_table(inner,('Speed km/h','Input %','Max lateral g','95th percentile g','Mean lateral g','Frames',
            'Front slip at peak','Rear slip at peak','Brake at peak %','Peak time s'),rows,
            (100,90,115,135,115,75,140,140,135,110),horizontal=True)
        self.label(inner,'Steering is normalized controller input. Tyre lateral slip is normalized telemetry, not a physical steering angle.',
                   10,MUTED,wrap=760).pack(anchor='w',pady=5)
        inner=panel('Reference braking observations')
        self._draw_reference_plot(inner,'Every-frame brake input and achieved deceleration',
            [('Braking',ORANGE,[(f['brake']*100,max(0.,-f['longitudinal_g']),f) for f in frames if f['brake']>0])],
            'Brake pedal (%)','Deceleration (g)')
        inner=panel('Reference power, torque and gearing')
        self._draw_power_curve(inner,shift)
        self._draw_reference_plot(inner,'Recorded torque at full throttle',
            [('Torque',GREEN,[(f['rpm'],f['torque_nm']/1.355817948,f) for f in frames
                              if f['throttle']>=.98 and f['brake']<=.02 and f['rpm']>700])],
            'RPM','Recorded torque (lb-ft)')
        rows=[(gear,number(ratio)) for gear,ratio in sorted(shift.get('rpm_per_mps_by_gear',{}).items(),key=lambda pair:float(pair[0]))]
        self._profile_table(inner,('Gear','Reference RPM per m/s'),rows,(100,220))
        rows=[(rpm,number(watts/745.699872)) for rpm,watts in sorted(shift.get('power_w_by_rpm',{}).items(),key=lambda pair:float(pair[0]))]
        self._profile_table(inner,('RPM','Reference full-throttle hp'),rows,(140,240))

    def _draw_reference_plot(self,parent,title,series,xlabel,ylabel,*,trace=False,colour_g=False,curves=(),describe=None,sequence_key=None):
        self.label(parent,title,11,TXT,True,wrap=760).pack(anchor='w',pady=(10,3))
        canvas=tk.Canvas(parent,bg=INSET,height=260,highlightthickness=0)
        canvas.pack(fill='x',pady=5)
        readout=tk.StringVar(value='Hover over a point to inspect its values.' if describe else 'Hover over an observation to inspect its recorded frame.')
        info=self.label(parent,'',9,MUTED,wrap=760);info.configure(textvariable=readout);info.pack(anchor='w')
        valid=[(name,color,[(float(x),float(y),frame) for x,y,frame in points
                            if math.isfinite(x) and math.isfinite(y)]) for name,color,points in series]
        all_points=[point for _,_,points in valid for point in points]
        if not all_points:
            canvas.create_text(170,130,text='No observations in this recording',fill=MUTED)
            return
        lines=[(name,color,[(float(x),float(y)) for x,y in points if math.isfinite(x) and math.isfinite(y)])
               for name,color,points in curves]
        bounds=[(x,y) for x,y,f in all_points]+[point for _,_,points in lines for point in points]
        xmin=min(0.,min(x for x,y in bounds));xmax=max(x for x,y in bounds)
        ymin=min(0.,min(y for x,y in bounds));ymax=max(y for x,y in bounds)
        xmax=max(xmin+1.,xmax)*1.03;ymax=max(ymin+.1,ymax)*1.06
        peak=max((abs(f.get('lateral_g',0.)) for x,y,f in all_points),default=1.) or 1.
        visible=[]
        from apex_ai.v5_map_lines import gradient_colour
        def draw(event=None):
            canvas.delete('all');visible.clear()
            width=max(320,canvas.winfo_width())
            def xy(x,y):return (64+(x-xmin)/(xmax-xmin)*(width-88),218-(y-ymin)/(ymax-ymin)*188)
            for i in range(6):
                x=xmin+(xmax-xmin)*i/5;y=ymin+(ymax-ymin)*i/5
                px,_=xy(x,ymin);_,py=xy(xmin,y)
                canvas.create_line(px,30,px,218,fill=LINE)
                canvas.create_line(64,py,width-24,py,fill=LINE)
                canvas.create_text(px,232,text=f'{x:.0f}',fill=MUTED,font=('Segoe UI',8))
                canvas.create_text(57,py,text=f'{y:.2f}',anchor='e',fill=MUTED,font=('Segoe UI',8))
            canvas.create_text(64,14,text=ylabel,anchor='w',fill=MUTED,font=('Segoe UI',9))
            canvas.create_text(width-24,252,text=xlabel,anchor='e',fill=MUTED,font=('Segoe UI',9))
            for name,color,points in valid:
                plotted=[];pixels=set();previous_sample=None
                for x,y,frame in points:
                    if trace and sequence_key:
                        sample=frame[sequence_key]
                        if previous_sample is not None and sample!=previous_sample+1:
                            if len(plotted)>=4:canvas.create_line(*plotted,fill=color,width=1.5,tags='reference_trace')
                            plotted=[]
                        previous_sample=sample
                    px,py=xy(x,y);plotted.extend((px,py));pixel=(round(px),round(py))
                    if pixel in pixels:continue
                    pixels.add(pixel);visible.append((px,py,name,frame))
                    shade=gradient_colour(abs(frame['lateral_g'])/peak,'#174490','#f1c75b') if colour_g else color
                    if not trace:canvas.create_oval(px-1.5,py-1.5,px+1.5,py+1.5,fill=shade,outline='',tags='reference_sample')
                if trace and len(plotted)>=4:canvas.create_line(*plotted,fill=color,width=1.5,tags='reference_trace')
            for name,color,points in lines:
                plotted=[value for point in points for value in xy(*point)]
                if len(plotted)>=4:canvas.create_line(*plotted,fill=color,width=2,tags='reference_fit')
        def inspect(event):
            if not visible:return
            px,py,name,f=min(visible,key=lambda p:(p[0]-event.x)**2+(p[1]-event.y)**2)
            if (px-event.x)**2+(py-event.y)**2>225:return
            if describe:
                readout.set(describe(name,f));return
            readout.set(f"{name} · {f['time_s']:.2f} s · {f['speed_kmh']:.2f} km/h · "
                        f"input {f['steering_input']*100:+.2f}% · lateral {abs(f['lateral_g']):.2f} g · "
                        f"longitudinal {f['longitudinal_g']:+.2f} g · throttle {f['throttle']*100:.2f}% · brake {f['brake']*100:.2f}%")
        canvas.bind('<Configure>',draw);canvas.bind('<Motion>',inspect)
        legend=tk.Frame(parent,bg=PANEL);legend.pack(fill='x')
        for name,color,_ in valid:
            self.label(legend,name,9,ACC if colour_g else color).pack(side='left',padx=(0,16))
        for name,color,_ in lines:
            self.label(legend,name,9,color).pack(side='left',padx=(0,16))
        if colour_g:self.label(legend,'Blue → yellow · higher lateral g',9,MUTED).pack(side='left')

    def _reconstruct_reference_speed(self,reference):
        if self._busy:return
        from apex_ai.v5_speed_reconstruction import build_report
        self.status.set('Rebuilding a speed plan from reference observations and checking spatial holdouts…')
        self._background(lambda:build_report(reference),self._show_speed_reconstruction)

    def _draw_reference_shifting(self,inner,p,source,reference_power):
        self.label(inner,'Shifts use only the reference lap. Each gear is held inside its recorded speed range; overlapping ranges retain the current gear. Apex laps do not train shifting.',
                   10,MUTED,wrap=760).pack(anchor='w',pady=5)
        if source and source.get('vehicle')==p['key']:
            try:
                from apex_ai.v5_shift import reference_shift_ranges
                table=reference_shift_ranges(source['reference_file'])
                self.label(inner,Path(table['reference_file']).name,10,TXT,wrap=760).pack(anchor='w',pady=4)
                rows=[(gear,band['min_kmh'],band['max_kmh'],band['frames']) for gear,band in table['ranges'].items()]
                self._profile_table(inner,('Gear','Minimum km/h','Maximum km/h','Reference frames'),rows,(80,180,180,180))
                self.label(inner,'Ranges are rounded outward to whole km/h. Gears absent from the reference are not guessed.',
                           10,MUTED,wrap=760).pack(anchor='w',pady=4)
            except (OSError,ValueError,KeyError) as exc:
                self.label(inner,'Reference gear ranges unavailable · '+str(exc),10,MUTED,wrap=760).pack(anchor='w')
        else:self.label(inner,'Choose a matching-car reference lap to provide gear speed ranges.',10,MUTED,wrap=760).pack(anchor='w')
        if reference_power.get('power_w_by_rpm'):
            self.label(inner,'Reference power curve · display only; does not choose gears.',10,MUTED,wrap=760).pack(anchor='w',pady=5)
            self._draw_power_curve(inner,reference_power)


    def _show_speed_reconstruction(self,report):
        win=tk.Toplevel(self);win.title('Reference speed reconstruction · validation only')
        win.geometry('1120x760');win.minsize(760,400);win.configure(bg=BG)
        footer=tk.Frame(win,bg=BG);footer.pack(side='bottom',fill='x',padx=12,pady=12)
        self.button(footer,'Back to Vehicles',win.destroy).pack(side='right')
        scroll=ScrollBox(win);scroll.pack(fill='both',expand=True,padx=10)
        def panel(title):
            outer,inner=self.panel(scroll.inner,pad=14);outer.pack(fill='x',pady=6)
            self.label(inner,title,12,ACC,True,wrap=680).pack(anchor='w')
            return inner
        inner=panel('Rebuilt from one reference lap · offline validation')
        car=report['car'];drive={0:'FWD',1:'RWD',2:'AWD'}[car['drivetrain']]
        self.label(inner,f"{Path(report['reference_file']).name}\nCar ID {car['car_ordinal']} · PI {car['car_pi']} · {drive}",
                   10,TXT,wrap=680).pack(anchor='w',pady=6)
        self.label(inner,'This offline report rebuilds a plan from reference-derived car envelopes and geometry. Live driving uses the restored reference-speed planner. This report uses the original line at neutral adjustment, before current vehicle grip corrections and live feedback.',
                   10,MUTED,wrap=680).pack(anchor='w',pady=5)
        delta=report['rebuilt_time_s']-report['anna_time_s']
        self.label(inner,f"Anna {report['anna_time_s']:.3f} s · rebuilt {report['rebuilt_time_s']:.3f} s · difference {delta:+.3f} s",
                   12,TXT,True,wrap=680).pack(anchor='w',pady=5)
        self.label(inner,f"{'Converged' if report['converged'] else 'Did not converge'} · {report['iterations']} reachability passes · original racing line only",
                   10,MUTED,wrap=680).pack(anchor='w')
        fit=report['fit'];held=report['heldout']
        n=lambda v:f'{v:.2f}' if isinstance(v,(int,float)) else '—'
        inner=panel('Accuracy against Anna at every recorded point')
        rows=[(title,n(fit[key]),n(held[key]),unit) for title,key,unit in (
            ('Mean absolute difference','mae_kmh','km/h'),('RMS difference','rmse_kmh','km/h'),
            ('Signed mean · positive = faster','bias_kmh','km/h'),('95th percentile absolute difference','p95_kmh','km/h'),
            ('Maximum absolute difference','max_kmh','km/h'),('Within 5% of Anna · minimum tolerance 1 km/h','within_5_percent','%'))]
        self._profile_table(inner,('Measurement','Full-lap fit','Held-out sections','Units'),rows,(360,130,160,80),horizontal=True)
        self.label(inner,f"Holdouts: {report['validation']['folds']} folds of {report['validation']['block_m']:.0f} m blocks, with {report['validation']['buffer_m']:.0f} m excluded around each held-out block. {report['heldout_coverage_percent']:.1f}% of points scored. This is not a grip-confidence percentage.",
                   10,MUTED,wrap=680).pack(anchor='w',pady=5)
        points=report['points']
        def describe(name,p):
            held=n(p['heldout_kmh'])
            return (f"{p['station_m']:.1f} m · Anna {p['anna_kmh']:.2f} · rebuilt {p['rebuilt_kmh']:.2f} "
                    f"({p['error_kmh']:+.2f}) · held-out {held} km/h · constraint: {p['limiter']}")
        inner=panel('Speed by track position')
        series=[(title,color,[(p['station_m'],p[key],p) for p in points if p[key] is not None])
                for title,color,key in (('Anna',ACC,'anna_kmh'),('Rebuilt',GREEN,'rebuilt_kmh'),('Held-out',ORANGE,'heldout_kmh'))]
        self._draw_reference_plot(inner,'Generated plan versus recorded speed',series,'Track position (m)','Speed (km/h)',trace=True,describe=describe,sequence_key='sample_index')
        series=[(title,color,[(p['station_m'],p[key],p) for p in points if p[key] is not None])
                for title,color,key in (('Rebuilt − Anna',GREEN,'error_kmh'),('Held-out − Anna',ORANGE,'heldout_error_kmh'))]
        self._draw_reference_plot(inner,'Signed speed difference · positive means faster than Anna',series,
            'Track position (m)','Difference (km/h)',trace=True,describe=describe,sequence_key='sample_index',
            curves=[('Equal speed',MUTED,[(0.,0.),(report['length_m'],0.)])])
        inner=panel('Observed lateral-demand envelope')
        self._draw_reference_plot(inner,'Required G from speed² × original path curvature',
            [('Reference peaks',ACC,[(p['speed_kmh'],p['required_g'],p) for p in report['anchors']])],
            'Speed (km/h)','Required lateral G',curves=[('Quadratic baseline',GREEN,[(p['speed_kmh'],p['g']) for p in report['lateral_curve']])],
            describe=lambda name,p:f"Observed peak · {p['speed_kmh']:.2f} km/h · {p['required_g']:.2f} G")
        counts=report['model']['counts']
        self.label(inner,f"{counts['lateral_bins']} lateral speed bins · {counts['acceleration_bins']} acceleration bins · {counts['braking_bins']} braking bins. Lateral fit is quadratic in speed within observed coverage.",
                   10,MUTED,wrap=680).pack(anchor='w',pady=5)
        inner=panel('Mini-sector differences')
        rows=[(s['mini_sector'],f"{s['start_m']:.0f}–{s['end_m']:.0f}",n(s['anna_time_s']),n(s['rebuilt_time_s']),
               f"{s['delta_s']:+.3f}",n(s['mae_kmh']),n(s['heldout']['mae_kmh']),n(s['max_kmh']),n(s['worst_station_m'])) for s in report['sectors']]
        self._profile_table(inner,('Mini','Meters','Anna s','Rebuilt s','Δ s','Mean |Δ| km/h','Held-out |Δ| km/h','Max |Δ| km/h','Worst meter'),
                            rows,(65,110,100,100,95,145,165,145,120),horizontal=True)
        inner=panel('Every recorded point · select and copy rows')
        rows=[(n(p['station_m']),n(p['time_s']),n(p['anna_kmh']),n(p['rebuilt_kmh']),f"{p['error_kmh']:+.2f}",
               n(p['heldout_kmh']),n(p['heldout_error_kmh']),f"{p['curvature']:.6f}",n(p['required_g']),n(p['fitted_g']),p['limiter']) for p in points]
        table=self._profile_table(inner,('Meters','Time s','Anna km/h','Rebuilt km/h','Δ km/h','Held-out km/h','Held-out Δ km/h',
            'Curvature 1/m','Required G','Fitted G','Constraint'),rows,(100,100,110,120,100,130,145,145,110,110,160),horizontal=True,fit_columns=False)
        table.configure(height=12)
        inner=panel('Interpretation and coverage')
        for warning in report['warnings']:self.label(inner,warning,10,MUTED,wrap=680).pack(anchor='w',pady=3)
        tk.Frame(scroll.inner,bg=BG,height=64).pack(fill='x')
        win.bind('<Escape>',lambda event:win.destroy() if not isinstance(event.widget,ttk.Treeview) else None,add='+')
        self.status.set('Reference reconstruction complete · no live driving or learned values changed')

    def _show_reference_frames(self,frames,descriptor):
        win=tk.Toplevel(self);win.title(f"Reference observations · {descriptor['lap_time_s']:.3f} s")
        win.geometry('1120x620');win.minsize(600,300);win.configure(bg=BG)
        self.label(win,f"{len(frames):,} reference frames · Ctrl+A to select all · Ctrl+C to copy",
                   11,TXT,wrap=1000).pack(anchor='w',padx=12,pady=10)
        buttons=tk.Frame(win,bg=BG);buttons.pack(side='bottom',fill='x',padx=12,pady=12)
        self.button(buttons,'Close',win.destroy).pack(side='right')
        self.button(buttons,'All recorded telemetry channels…',
                    lambda:self._show_reference_telemetry(descriptor)).pack(side='left')
        win.bind('<Escape>',lambda event:win.destroy() if not isinstance(event.widget,ttk.Treeview) else None,add='+')
        host=tk.Frame(win,bg=BG);host.pack(fill='both',expand=True,padx=12,pady=(0,8))
        def n(v):return f'{v:.2f}' if isinstance(v,(int,float)) else '—'
        rows=[(n(f['time_s']),n(f['speed_kmh']),n(f['steering_input']*100),n(f['lateral_g']),n(f['longitudinal_g']),
               n(f['throttle']*100),n(f['brake']*100),f['gear'],n(f['rpm']),n(f['power_w']/745.699872),
               n(f['torque_nm']/1.355817948),n(f.get('front_slip_angle')),n(f.get('rear_slip_angle')),
               n(f.get('front_slip')),n(f.get('rear_slip')),n(f['yaw_rate']),n(f['heading'])) for f in frames]
        table=self._profile_table(host,('Time s','Speed km/h','Input %','Lateral g','Longitudinal g','Throttle %',
            'Brake %','Gear','RPM','Power hp','Torque lb-ft','Front lateral slip','Rear lateral slip',
            'Front combined slip','Rear combined slip','Yaw rate rad/s','Heading rad'),rows,(100,110,100,110,130,100,100,75,100,100,110,140,140,160,160,140,120),horizontal=True)
        table.configure(height=18)
        return win

    def _show_reference_telemetry(self,descriptor):
        import csv
        try:
            with Path(descriptor['reference_file']).open(encoding='utf-8-sig',newline='') as stream:
                reader=csv.reader(stream);columns=next(reader);rows=list(reader)
        except (OSError,ValueError,StopIteration) as error:
            messagebox.showerror('Reference telemetry',str(error),parent=self)
            return
        win=tk.Toplevel(self);win.title('Reference · all recorded telemetry channels')
        win.geometry('1120x620');win.minsize(600,300);win.configure(bg=BG)
        self.label(win,f'{len(rows):,} frames · {len(columns)} channels · original CSV names and units',
                   11,TXT,wrap=1000).pack(anchor='w',padx=12,pady=10)
        controls=tk.Frame(win,bg=BG);controls.pack(side='bottom',fill='x',padx=12,pady=12)
        self.button(controls,'Close',win.destroy).pack(side='right')
        host=tk.Frame(win,bg=BG);host.pack(fill='both',expand=True,padx=12,pady=(0,8))
        font=tkfont.Font(self,font=ttk.Style(self).lookup('A.Treeview','font'))
        widths=[max(150,font.measure(column)+28) for column in columns]
        table=self._profile_table(host,columns,rows,widths,horizontal=True,fit_columns=False)
        table.configure(height=18)
        return win

    def _vehicle_history_entries(self,folder,revision):
        with self._history_read_lock:
            return self._load_vehicle_history(folder,revision)

    def _load_vehicle_history(self,folder,revision):
        directory=folder/'learning_history'
        try:session_stamp=(directory/'session.json').stat().st_mtime_ns
        except OSError:session_stamp=None
        key=(str(folder),session_stamp)
        cache=getattr(self,'_vehicle_history_cache',None)
        if cache is None or cache['key']!=key or revision<cache['revision']:
            cache=dict(key=key,revision=0,entries={},retry=set())
            paths=[path for path in directory.glob('*.json') if path.stem.isdecimal() and int(path.stem)<=revision]
        else:
            start=max(cache['revision']+1,revision-HISTORY_WINDOW_LIMIT+1)
            paths=[directory/f'{number:08d}.json' for number in range(start,revision+1)]
        paths.extend(directory/f'{number:08d}.json' for number in cache['retry'])
        cache['retry']=set()
        for path in paths:
            try:
                entry=json.loads(path.read_bytes())
                if entry['revision']==int(path.stem):cache['entries'][entry['revision']]=entry
            except FileNotFoundError:pass
            except (OSError,ValueError,KeyError,TypeError):cache['retry'].add(int(path.stem))
        ordered=sorted(cache['entries'].values(),key=lambda entry:entry['revision'],reverse=True)
        retained=0;entries=[]
        for entry in ordered:
            if retained>=HISTORY_WINDOW_LIMIT:cache['entries'].pop(entry['revision']);continue
            retained+=max(1,int(entry.get('windows',1)))
            entries.append(entry)
        cache['revision']=revision
        self._vehicle_history_cache=cache
        return entries

    def _draw_power_curve(self,parent,shift):
        from apex_ai.v5_powertrain_discovery import PowertrainDiscovery
        engine=PowertrainDiscovery(shift)
        canvas=tk.Canvas(parent,bg=INSET,height=280,highlightthickness=0)
        canvas.pack(fill='x',pady=8)
        def draw(event=None):
            canvas.delete('all')
            width=max(300,canvas.winfo_width())
            if not engine.rpms:
                canvas.create_text(width/2,140,text='Awaiting power measurements',fill=MUTED)
                return
            maximum=max(engine.rpms[-1],engine.upper_rpm)*1.03
            top=max(engine.watts)*1.1/745.699872
            grid=[engine.rpms[0]+(engine.rpms[-1]-engine.rpms[0])*i/400 for i in range(401)]
            samples=[(rpm,engine.smoothed_power_at(rpm)) for rpm in grid]
            torque_top=max((watts*60/(2*math.pi*rpm)/1.355817948 for rpm,watts in samples
                            if watts is not None and rpm>0),default=1.)*1.1
            def xy(rpm,hp):
                return 58+rpm/maximum*(width-120),240-hp/max(1.,top)*210
            for i in range(6):
                rpm=maximum*i/5
                x,y=xy(rpm,0)
                canvas.create_line(x,30,x,240,fill=LINE)
                canvas.create_text(x,254,text=f'{rpm:,.0f}',fill=MUTED,font=('Segoe UI',9))
                hp=top*i/5
                x,y=xy(0,hp)
                canvas.create_line(x,y,width-62,y,fill=LINE)
                canvas.create_text(x-6,y,text=f'{hp:.0f}',anchor='e',fill=MUTED,font=('Segoe UI',9))
            canvas.create_text(20,14,text='hp',fill=ACC)
            canvas.create_text(width-23,14,text='lb-ft',fill=GREEN)
            for i in range(6):
                torque=torque_top*i/5
                y=240-i/5*210
                canvas.create_text(width-56,y,text=f'{torque:.0f}',anchor='w',
                                   fill=GREEN,font=('Segoe UI',9))
            canvas.create_text(width-62,274,text='RPM',anchor='e',fill=MUTED)
            pixels={tuple(round(v) for v in xy(rpm,watts/745.699872))
                    for rpm,watts in zip(engine.rpms,engine.watts)}
            for x,y in pixels:
                canvas.create_oval(x-1,y-1,x+1,y+1,fill=MUTED,outline='',tags='power_sample')
            segment=[]
            torque_segment=[]
            for rpm,watts in samples:
                if watts is not None:
                    segment.extend(xy(rpm,watts/745.699872))
                    torque=watts*60/(2*math.pi*rpm)/1.355817948 if rpm>0 else 0.
                    torque_segment.extend((xy(rpm,0)[0],240-torque/torque_top*210))
                else:
                    if len(segment)>=4:canvas.create_line(*segment,fill=ACC,width=2,tags='power_curve')
                    if len(torque_segment)>=4:canvas.create_line(*torque_segment,fill=GREEN,width=2,tags='torque_curve')
                    segment=[]
                    torque_segment=[]
            if len(torque_segment)>=4:canvas.create_line(*torque_segment,fill=GREEN,width=2,tags='torque_curve')
            if len(segment)>=4:canvas.create_line(*segment,fill=ACC,width=2,tags='power_curve')
            if engine.upper_rpm:
                x,_=xy(engine.upper_rpm,0)
                canvas.create_line(x,30,x,240,fill=ORANGE,dash=(4,3))
                canvas.create_text(x-4,19,text=f'Limiter {engine.upper_rpm:,.0f}',anchor='e',fill=ORANGE)
        canvas.bind('<Configure>',draw)
        self.label(parent,'Grey · recorded power   Cyan · smooth fitted power   Green · torque from power   Amber · learned limiter',
                   9,MUTED,wrap=760).pack(anchor='w')

    def _draw_steering_grip(self,parent,surface):
        self.label(parent,'Reference steering input and achieved lateral g',11,ACC,True).pack(anchor='w',pady=(10,0))
        self.label(parent,f"{surface['frames']:,} frames · steering input {surface['min_steering_percent']:.1f}% to "
                   f"{surface['max_steering_percent']:.1f}% · peak {surface['max_lateral_g']:.2f} g",
                   10,MUTED).pack(anchor='w')
        if 'min_speed_kmh' in surface:
            self.label(parent,f"Observed speed range · {surface['min_speed_kmh']:.1f}–{surface['max_speed_kmh']:.1f} km/h",
                       9,MUTED).pack(anchor='w')
        if 'max_front_slip_angle' in surface:
            self.label(parent,f"Peak axle-mean lateral slip · front {surface['max_front_slip_angle']:.2f} · "
                       f"rear {surface['max_rear_slip_angle']:.2f} · "
                       f"frames above 1.0 · front {surface['front_slip_frames']:,} · rear {surface['rear_slip_frames']:,}",
                       9,MUTED,wrap=760).pack(anchor='w')
        canvas=tk.Canvas(parent,bg=INSET,height=330,highlightthickness=0)
        canvas.pack(fill='x',pady=6)
        readout=tk.StringVar(value='Hover over a cell for its recorded maximum and sample count.')
        info=self.label(parent,'',9,MUTED)
        info.configure(textvariable=readout)
        info.pack(anchor='w')
        from apex_ai.v5_map_lines import gradient_colour
        top=max(1.,surface['max_lateral_g'])
        maximum=max(100,max(cell['speed_kmh'] for cell in surface['cells'])+10)
        drawn={}
        def draw(event=None):
            canvas.delete('all');drawn.clear()
            w=max(320,canvas.winfo_width());h=330
            x=lambda v:56.+v/maximum*(w-76.)
            y=lambda v:20.+(100.-v)/200.*(h-70.)
            for cell in surface['cells']:
                ratio=cell['max_lateral_g']/top
                color=(gradient_colour(ratio*2.,'#174490','#58cde5') if ratio<.5 else
                       gradient_colour((ratio-.5)*2.,'#58cde5','#f1c75b'))
                item=canvas.create_rectangle(x(cell['speed_kmh']-5),y(cell['steering_percent']+2.5),
                                             x(cell['speed_kmh']+5),y(cell['steering_percent']-2.5),
                                             fill=color,outline='')
                drawn[item]=cell
            canvas.create_line(x(0),y(0),x(maximum),y(0),fill=LINE)
            for steer in (-100,-50,0,50,100):
                canvas.create_text(49,y(steer),text=f'{steer:+d}%',anchor='e',fill=MUTED)
            for speed in range(0,maximum+1,50):
                canvas.create_text(x(speed),h-38,text=str(speed),fill=MUTED)
            canvas.create_text(w/2,h-13,text='Speed (km/h) · blue to yellow = higher achieved lateral g',fill=MUTED)
        def inspect(event):
            cells=[drawn[item] for item in canvas.find_overlapping(event.x,event.y,event.x,event.y) if item in drawn]
            if not cells:return
            cell=cells[-1]
            readout.set(f"{cell['speed_kmh']} km/h · input {cell['steering_percent']:+d}% · max {cell['max_lateral_g']:.2f} g · "
                        f"95th percentile {cell['p95_lateral_g']:.2f} g · {cell['frames']} frames · "
                        f"peak at {cell['peak_time_s']:.2f} s · "
                        f"front/rear lateral slip {cell.get('peak_front_slip_angle') or 0.:.2f}/{cell.get('peak_rear_slip_angle') or 0.:.2f}")
        canvas.bind('<Configure>',draw)
        canvas.bind('<Motion>',inspect)
        self.label(parent,'Cells cover 10 km/h and 5% steering input. Blank cells have no observations. Steering input is recorded without wheel-angle conversion.',
                   9,MUTED,wrap=760).pack(anchor='w')

    def _draw_vehicle_grip(self,vehicle):
        for child in self._vehicle_grip_frame.winfo_children():child.destroy()
        outer,parent=self.panel(self._vehicle_grip_frame,pad=14)
        outer.pack(fill='x',pady=5)
        self.label(parent,'Lateral grip by speed',12,ACC,True).pack(anchor='w')
        profile=self._vehicle_reference_profile or {}
        descriptor=profile.get('values',{}).get('anna_baseline',{})
        reference=descriptor.get('grip_values',{})
        values=driving_profile(vehicle,descriptor)['values'] if vehicle else {}
        frames=[frame for frame in self._vehicle_reference_samples if frame['at_lateral_limit']]
        canvas=tk.Canvas(parent,bg=INSET,height=300,highlightthickness=0)
        canvas.pack(fill='x',pady=8)
        blue='#589cff'
        green='#65db83'
        reference_points=grip_fit_points(reference)
        reference_fit=grip_parabola(reference)
        learned_points={}  # No Apex-derived grip curve.
        visible={}
        max_speed=max((f['speed_kmh'] for f in frames),default=0.)
        max_g=max((abs(f['lateral_g']) for f in frames),default=0.)
        readout=tk.StringVar(master=parent)
        def inspect(event):
            nearest=min(visible,key=lambda pos:(pos[0]-event.x)**2+(pos[1]-event.y)**2,default=None)
            if nearest is None or math.hypot(nearest[0]-event.x,nearest[1]-event.y)>12:
                readout.set('')
                return
            f=visible[nearest]
            readout.set(f"{f['time_s']:.2f} s · {f['speed_kmh']:.2f} km/h · lateral {abs(f['lateral_g']):.2f} g · "
                        f"steering {f['steering_input']*100:+.1f}% · throttle {f['throttle']*100:.1f}% · brake {f['brake']*100:.1f}%")

        def draw(event=None):
            canvas.delete('all')
            width=max(300,canvas.winfo_width());height=300
            maximum=max(grip_display_max_kmh(values),grip_display_max_kmh(reference),10*math.ceil(max_speed/10))
            count=max(320,int(width-76))
            xs=sorted({maximum*i/count for i in range(count+1)} | set(learned_points))
            baseline_x=[]
            if reference_points:
                low,high=reference_points[0][0]*3.6,reference_points[-1][0]*3.6
                baseline_x=sorted({low,high} | {speed for speed in xs if low<speed<high})
            baseline=[reference_fit(speed/3.6) for speed in baseline_x]
            actual=[planning_grip_g(speed/3.6,values) for speed in xs] if learned_points else []
            top=1.15*max([1.,max_g,*baseline,*actual,*learned_points.values(),*(g for _,g in reference_points)])
            def xy(speed,g):return (54.+speed/maximum*(width-76.),height-38.-g/top*(height-62.))
            label_step=10*max(1,math.ceil(60*maximum/(10*(width-76))))
            for speed in range(0,maximum+1,10):
                x,y=xy(speed,0.)
                canvas.create_line(x,24,x,y,fill=LINE)
                if speed%label_step==0 or speed==maximum:
                    canvas.create_text(x,y+13,text=str(speed),fill=MUTED,font=('Segoe UI',9))
            for i in range(5):
                g=top*i/4;x,y=xy(0.,g)
                canvas.create_line(x,y,width-22.,y,fill=LINE)
                canvas.create_text(x-8,y,text=f'{g:.2f}',anchor='e',fill=MUTED,font=('Segoe UI',9))
            canvas.create_text(width-22,height-3,text='Speed km/h',anchor='e',fill=MUTED,font=('Segoe UI',9))
            canvas.create_text(14,12,text='g',fill=MUTED,font=('Segoe UI',9))
            visible.clear()
            for f in frames:
                x,y=xy(f['speed_kmh'],abs(f['lateral_g']))
                pixel=(round(x),round(y))
                if pixel in visible:continue
                visible[pixel]=f
                canvas.create_oval(x-1,y-1,x+1,y+1,fill=DIM,outline='',tags='grip_frame')
            for speeds,series,color,tag in ((baseline_x,baseline,blue,'reference_fit'),(xs,actual,green,'learned_fit')):
                if len(series)>1:
                    coords=[coord for speed,g in zip(speeds,series) for coord in xy(speed,g)]
                    width_px=4 if tag=='reference_fit' and actual else 2
                    canvas.create_line(*coords,fill=color,width=width_px,tags=tag)
            for speed,g in reference_points:
                x,y=xy(speed*3.6,g)
                canvas.create_oval(x-2,y-2,x+2,y+2,fill=blue,outline='',tags='grip_reference')
            for speed,g in learned_points.items():
                x,y=xy(speed,g)
                canvas.create_oval(x-2,y-2,x+2,y+2,fill=green,outline='',tags='grip_learned')
        canvas.bind('<Configure>',draw)
        canvas.bind('<Motion>',inspect)
        canvas.bind('<Leave>',lambda _:readout.set(''))
        legend='Blue · reference grip fit' if reference_points else 'No lateral-limit cornering samples in this reference'
        if len(reference_points)>=3:legend='Blue · peak cornering g per km/h and quadratic fit'
        if learned_points:legend+='    Green · learned available grip'
        if frames:legend+='    Grey · lateral-limit frames'
        self.label(parent,legend,9,TXT,wrap=760).pack(anchor='w')
        info=self.label(parent,'',9,MUTED,wrap=760)
        info.configure(textvariable=readout);info.pack(anchor='w')

    def _tracks(self,track=None):
        if track is None:
            self.heading('Track Library','Select a track to browse its reference and APEX AI laps.')
        else:
            self.heading(track['name'],f"{len(track['laps'])} saved laps")

        controls=tk.Frame(self.body,bg=BG);controls.pack(fill='x',pady=6)
        if track is not None:self.button(controls,'Back to Tracks',lambda:self.show('Tracks')).pack(side='left',padx=(0,8))
        self.record_status=self.button(controls,'',self._toggle_recording,True)
        self.record_status.pack(side='left')
        self._sync_record_button()
        if track is None:
            groups=self._library_tracks()
            table=self._tree(self.body,('Track','Reference laps','APEX AI laps'),(360,150,150))
            for i,group in enumerate(groups):
                refs=sum(lap['kind']=='Reference Lap' for lap in group['laps'])
                table.insert('','end',iid=str(i),values=(group['name'],refs,len(group['laps'])-refs))
            def open_track(event=None):
                selected=table.selection()
                if len(selected)==1:self.show('Tracks',groups[int(selected[0])])
            table.bind('<Double-1>',lambda e:open_track() if table.identify_row(e.y) else None)
            table.bind('<Return>',open_track)
            def rename_track():
                selected=table.selection()
                if selected:
                    group=groups[int(selected[0])]
                    if group.get('name_keys'):
                        self._rename('track_names',group['name_keys'],group['name'],'Rename Track')
                    else:messagebox.showinfo('Rename Track','These laps have no identified track.',parent=self)
            if groups:table.selection_set('0')
            def delete_tracks(indices):
                chosen=[groups[i] for i in indices]
                self._delete_laps(chosen[0],other_tracks=chosen[1:])
            delete_selected=self._bind_delete(table,delete_tracks)
            def track_actions(menu,row):
                if row:
                    chosen=[groups[int(i)] for i in table.selection()]
                    if len(chosen)==1:
                        menu.add_command(label='View laps',command=open_track)
                        menu.add_command(label='Rename track…',command=rename_track)
                        menu.add_command(label='Delete track and laps…',accelerator='Del',command=delete_selected)
                    else:
                        menu.add_command(label=f'Delete {len(chosen)} tracks and laps…',accelerator='Del',command=delete_selected)
                    menu.add_separator()
                menu.add_command(label='Refresh',command=lambda:self.show('Tracks'))
            self._library_menu(table,track_actions)
            return
        for kind,title in (('Reference Lap','Reference Laps'),('APEX AI Lap','APEX AI Laps')):
            rows=[lap for lap in track['laps'] if lap['kind']==kind]
            self._track_lap_section(track,title,rows)

    def _track_lap_section(self,track,title,rows):
        panel,inside=self.panel(self.body);panel.pack(fill='x',pady=6)
        self.label(inside,f'{title} ({len(rows)})',12,ACC,True).pack(anchor='w')
        if not rows:return
        table=self._tree(inside,('Timestamp','Car / PI','Duration','Complete'),(225,170,100,85))
        table.configure(height=min(6,len(rows)))
        for i,item in enumerate(rows):
            table.insert('','end',iid=str(i),sort_values={'Timestamp':item['created'],'Duration':item['duration_s']},values=(item['meta'].get('margin_reference_name',local_time(item['created'])),
                f"{self._vehicle_name(item['car'])} / {item['pi']}",f"{item['duration_s']:.1f}s",'Yes' if item['complete'] else 'No'))
        delete_selected=self._bind_delete(table,lambda indices:self._delete_laps(track,[rows[i] for i in indices]))
        def lap_actions(menu,row):
            if row:
                lap=rows[int(row)]
                chosen=[rows[int(i)] for i in table.selection()]
                if len(chosen)==1 and lap['kind']=='Reference Lap' and lap['complete']:
                    menu.add_command(label='Set as reference',command=lambda:self._action(lambda:self.backend.set_reference(lap['path'])))
                menu.add_command(label='Delete lap…' if len(chosen)==1 else f'Delete {len(chosen)} laps…',
                                 accelerator='Del',command=delete_selected)
                menu.add_separator()
            menu.add_command(label='Back to tracks',command=lambda:self.show('Tracks'))
        self._library_menu(table,lap_actions)

    def _library_tracks(self):
        cfg=self.backend.settings
        return library_tracks(self.backend.lap_list(),cfg['track_names'],cfg['removed_reference_tracks'])

    def _library_menu(self,table,actions):
        menu=tk.Menu(table,tearoff=False)
        def popup(event):
            row=table.identify_row(event.y) if event.widget==table else ''
            if row and row not in table.selection():table.selection_set(row)
            menu.delete(0,'end')
            actions(menu,row)
            try:menu.tk_popup(event.x_root,event.y_root)
            finally:menu.grab_release()
        table.bind('<Button-3>',popup)

    def _delete_laps(self,track,selection=None,other_tracks=()):
        if self._busy:return
        whole=selection is None
        target=(f"1 track ({track['name']}) and all {len(track['laps'])} listed laps" if whole else
                f"{len(selection)} selected {'lap' if len(selection)==1 else 'laps'} on {track['name']}")
        if other_tracks:
            count=sum(len(t['laps']) for t in (track,*other_tracks))
            target=f'{1+len(other_tracks)} selected tracks and all {count} listed laps'
        if not messagebox.askyesno('Delete track' if whole else 'Delete lap',
                f'Are you sure?\n\n{target} will be permanently deleted.',parent=self,default='no',icon='warning'):return
        try:
            for group in (track,*other_tracks):self.backend.delete_library_laps(group,selection)
        except (OSError,ValueError,RuntimeError) as exc:
            messagebox.showerror('Delete track or lap',str(exc),parent=self)
            self._index_tracks();self.show('Tracks')
            return
        self._index_tracks()
        remaining=None
        if not whole:
            paths={r['path'] for r in track['laps']}-{r['path'] for r in selection}
            remaining=next((g for g in self._library_tracks() if any(r['path'] in paths for r in g['laps'])),None)
        self.show('Tracks',remaining)
    def _toggle_recording(self):
        self._action(self.backend.toggle_reference_capture)

    def _sync_record_button(self):
        label='Stop Recording' if self.backend.recording() else 'Start Recording'
        text=f'{label}  ·  F9'
        if self.record_status['text']!=text:self.record_status.configure(text=text)

    def _telemetry(self):
        self.heading('Import / Export','Transfer vehicle models and telemetry logs as ZIP files.')
        row=tk.Frame(self.body,bg=BG);row.pack(fill='x',pady=4)
        self.button(row,'Import Vehicle Models',lambda:self._import('vehicles')).pack(side='left')
        self.button(row,'Export Vehicle Models',self._vehicle_export_picker).pack(side='left',padx=9)
        row=tk.Frame(self.body,bg=BG);row.pack(fill='x',pady=4)
        self.button(row,'Import Telemetry Logs',lambda:self._import('telemetry')).pack(side='left')
        self.button(row,'Export Telemetry Logs',self._telemetry_export_picker).pack(side='left',padx=9)

    def _telemetry_export_picker(self):
        win=tk.Toplevel(self);win.title('Export Telemetry Logs');win.geometry('900x420');win.configure(bg=BG)
        win.transient(self);win.grab_set()
        table=self._tree(win,('Track','Started','Car','Laps'),(140,160,500,60))
        entries=[]
        empty=self.label(win,'No saved telemetry logs to export.',11,MUTED)
        def refresh():
            entries[:]=self.backend.session_list()
            table.delete(*table.get_children())
            for i,e in enumerate(entries):
                table.insert('','end',iid=str(i),sort_values={'Started':e['created']},values=(e['track_name'],local_time(e['created']),self._telemetry_car_label(e['car']),e['laps']))
            table.apply_sort()
            if entries:empty.pack_forget()
            else:empty.pack(pady=4)
        def export(event=None):
            ids=[entries[int(i)]['id'] for i in table.selection()]
            if ids and not self._busy and self._export('telemetry',ids,win):win.destroy()
            return 'break'
        def export_all():
            table.selection_set(table.get_children())
            export()
        def import_logs():
            if not self._busy and self._import('telemetry',win):win.destroy()
        refresh()
        def remove(indices):
            if self._busy:return
            ids=[entries[i]['id'] for i in indices]
            count=len(ids)
            target=f"{count} telemetry {'log' if count==1 else 'logs'}"
            if not messagebox.askyesno('Delete telemetry logs',
                    f'Are you sure?\n\n{target} will be permanently deleted.',parent=win,default='no',icon='warning'):return
            try:self.backend.delete_sessions(ids)
            except (OSError,ValueError) as exc:messagebox.showerror('Delete telemetry logs',str(exc),parent=win)
            refresh()
        delete_selected=self._bind_delete(table,remove)
        def actions(menu,row):
            count=len(table.selection())
            if count:
                menu.add_command(label='Export selected logs…',accelerator='Enter',command=export)
                menu.add_command(label=f"Delete {count} {'log' if count==1 else 'logs'}…",
                                 accelerator='Del',command=delete_selected)
                menu.add_separator()
            menu.add_command(label='Select all',accelerator='Ctrl+A',command=lambda:table.selection_set(table.get_children()))
            menu.add_command(label='Clear selection',accelerator='Esc',command=lambda:table.selection_remove(table.selection()))
            menu.add_separator()
            menu.add_command(label='Import telemetry logs…',command=import_logs)
            menu.add_command(label='Export all logs…',command=export_all)
            menu.add_command(label='Refresh',command=refresh)
        self._library_menu(table,actions)
        self._export_picker_controls(win,table,'Export Selected Logs',export)

    def _vehicle_export_picker(self):
        models=[m for m in self.backend.vehicle_list() if m.get('generation') or m.get('has_history')]
        win=tk.Toplevel(self);win.title('Export Vehicle Models');win.geometry('750x420');win.configure(bg=BG)
        win.transient(self);win.grab_set()
        table=self._tree(win,('Vehicle','PI','Drivetrain','Source'),(270,80,120,110))
        for i,model in enumerate(models):
            drive={0:'FWD',1:'RWD',2:'AWD'}.get(model.get('drivetrain'),'—')
            table.insert('','end',iid=str(i),values=(self._vehicle_name(model['ordinal']),model['pi'],drive,'Learned vehicle' if model.get('generation') or model.get('learning_revision') else 'History only'))
        if not models:self.label(win,'No saved vehicle models to export.',11,MUTED).pack(pady=4)
        def export(event=None):
            ids=[models[int(i)]['key'] for i in table.selection()]
            if ids and not self._busy and self._export('vehicles',ids,win):win.destroy()
            return 'break'
        def actions(menu,row):
            menu.add_command(label='Export selected models…',accelerator='Enter',command=export,
                             state='normal' if table.selection() else 'disabled')
            menu.add_separator()
            menu.add_command(label='Select all',accelerator='Ctrl+A',command=lambda:table.selection_set(table.get_children()))
            menu.add_command(label='Clear selection',accelerator='Esc',command=lambda:table.selection_remove(table.selection()))
        self._library_menu(table,actions)
        self._export_picker_controls(win,table,'Export Selected Models',export)

    def _export_picker_controls(self,win,table,label,export):
        row=self._picker_footer(win)
        self.button(row,'Back',win.destroy).pack(side='left',padx=5)
        submit=self.button(row,label,export,True);submit.pack(side='left',padx=5)
        submit.configure(state='disabled')
        table.bind('<<TreeviewSelect>>',lambda event:submit.configure(state='normal' if table.selection() else 'disabled'))
        table.bind('<Return>',export)
        table.focus_set()

    def _export(self,kind,selected_ids=None,parent=None):
        filename=f'APEX5_{kind.title()}_Export.zip'
        if kind=='telemetry' and selected_ids:
            suffix=selected_ids[0] if len(selected_ids)==1 else f'{len(selected_ids)}_logs'
            filename=f'APEX5_Telemetry_{suffix}.zip'
        path=filedialog.asksaveasfilename(parent=parent or self,title='Export '+kind,defaultextension='.zip',
                        initialfile=filename,filetypes=[('ZIP archive','*.zip')])
        if not path:return
        self._background(lambda:self.backend.export(kind,path,selected_ids),lambda result:messagebox.showinfo('Export',f"Exported {result['files']} files to:\n{result['file']}",parent=self))
        return True
    def _import(self,kind,parent=None):
        path=filedialog.askopenfilename(parent=parent or self,title='Import '+kind,filetypes=[('ZIP archive','*.zip')])
        if not path:return
        # Default to non-destructive; user can explicitly approve replacing a conflicting version.
        def run():
            try:return self.backend.import_data(kind,path,replace=False)
            except FileExistsError as e:return {'conflict':str(e)}
        def done(result):
            if result.get('conflict'):
                if messagebox.askyesno('Conflicting files',result['conflict']+'\n\nReplace existing files in place?',parent=self):
                    self._background(lambda:self.backend.import_data(kind,path,replace=True),lambda r:self._done_import(r))
            else:self._done_import(result)
        self._background(run,done)
        return True
    def _done_import(self,result):
        self._index_tracks()
        messagebox.showinfo('Import complete',f"Imported {result['added_or_replaced']} files.",parent=self)
        self.show(self.page)
    def _refresh_drive_map(self,live):
        widget=self.track_map
        if widget is None or not widget.winfo_exists():return
        run=self.backend.runner.run_dir if self.backend.driving() else None
        if run is not None and (run/'reference_geometry.csv').is_file():
            geometry=run/'reference_geometry.csv'
        else:
            selected=self.backend.settings.get('demonstration_file')
            geometry=Path(selected) if selected else None
        if run is not None and (run/'track_awareness.json').is_file():
            map_file=run/'track_awareness.json'
        else:
            map_file=None
            if geometry and geometry.is_file() and geometry.name!='reference_geometry.csv':
                key=str(geometry.resolve())
                if getattr(self,'_source_map_key',None)!=key:
                    import hashlib
                    self._source_map_digest=hashlib.sha256(geometry.read_bytes()).hexdigest()[:20]
                    self._source_map_key=key
                map_file=DATA/'tracks'/(self._source_map_digest+'.json')
        widget.update(geometry,map_file,live)
        if not self.backend.driving():widget.set_live_inputs()
        if self.overlay and self.overlay.visible:
            self.overlay.sync(widget,manual=not self.backend.driving())
            if widget._car:self.overlay.move_car(*widget._car)
            elif self.overlay._marker:self.overlay.canvas.itemconfigure(self.overlay._marker,state='hidden')

    def _poll_frame(self):
        if self._closed:return
        receiver=self.backend.runner.frame_receiver
        overlay_visible=self.overlay and self.overlay.visible
        active=overlay_visible or (self.page=='Drive' and receiver is not None)
        try:
            frame=newest_frame(receiver) if receiver else None
            if not receiver and overlay_visible:
                sample=self.backend.manual_display_frame()
                if sample:
                    stamp,packet=sample
                    if stamp>self._display_stamp and time.perf_counter_ns()-stamp<500_000_000:
                        self._recognize_track(stamp,packet)
                        self.track_map.time_manual_frame(packet)
                        frame=(stamp,packet.pos_x,packet.pos_z,SteeringController.world_course(packet))
            if active:
                if frame and frame[0]>self._display_stamp and time.perf_counter_ns()-frame[0]<500_000_000:
                    stamp,x,z,heading=frame[:4]
                    self._display_stamp=stamp
                    if self.page=='Drive' and self._map_mode.get()=='live':
                        self.track_map.move_car(x,z,heading)
                        if len(frame)>=11:self.track_map.set_live_inputs(frame[8],frame[9],frame[10],frame[4],frame[7],frame[5],frame[6],
                            slips=frame[11:15] if len(frame)>=15 else None,
                            lateral_slips=frame[15:19] if len(frame)>=19 else None)
                    else:self.track_map._car=x,z,heading
                    if overlay_visible:self.overlay.move_car(x,z,heading)
        finally:
            self.after(8 if active else 200,self._poll_frame)

    def _poll(self):
        if self._closed:return
        for _ in range(60):
            try:kind,value=self.events.get_nowait()
            except queue.Empty:break
            if kind=='background_result':
                callback,result,error=value;self._busy=False
                if error:messagebox.showerror('APEX AI',error,parent=self)
                elif callback:callback(result)
                if self._pending_drive_toggle:
                    self._pending_drive_toggle=False
                    self._toggle_apex()
            elif kind=='learning_history_result':
                token,entries,error=value
                self._learning_history_pending=False
                requested=self._learning_history_requested
                if requested and token==requested[0]:
                    if not error:self._render_learning_history(entries)
                elif requested:self._start_history_read()
            elif kind=='drive_stop_requested':self.status.set('Stopping APEX...')
            elif kind=='track_index':
                version,tracks=value
                if version==self._track_index_version:self._recognizer=TrackRecognizer(tracks)
            elif kind=='lap_saved' and value.get('source')=='REFERENCE' and value.get('complete'):
                self._index_tracks()
            elif kind=='toggle':
                self._toggle_apex()
            elif kind=='toggle_map':self._toggle_map()
            elif kind=='record_toggle':self._toggle_recording()
            elif kind=='calibration_toggle':self._toggle_steering_calibration()
            elif kind=='calibration_started':self.status.set('Measuring steering')
            elif kind=='calibration_exited':
                self.status.set('Steering calibration ready' if value['exit_code']==0 else 'Steering calibration stopped')
            elif kind=='started':self.status.set('APEX driving')
            elif kind=='exited':
                self.status.set('APEX offline')
                if self.page in ('Drive','Import / Export','Vehicles'):self.show(self.page)
        self.after(20,self._poll)
        now=time.monotonic()
        if now<self._next_dashboard_refresh:return
        self._next_dashboard_refresh=now+.10
        if self.page=='Tracks':self._sync_record_button()
        if self.page=='Vehicles':self._refresh_vehicle_profile()
        if self.backend.recording() and not self.backend.manual_session_enabled:
            sample=self.backend.recorder.latest_sample
            if sample and sample[1].is_race_on and time.perf_counter_ns()-sample[0]<500_000_000:
                self._recognize_track(*sample)
        if self.page=='Drive' or (self.overlay and self.overlay.visible):
            live=self.backend.live()
            if self.page=='Drive':
                self._sync_map_button()
                label='DISENGAGE APEX  ·  F8' if self.backend.driving() else 'ENGAGE APEX  ·  F8'
                if self.drive_button.cget('text')!=label:self.drive_button.configure(text=label)
                self._update_learning(live)
                label=''
                if live and live.get('vehicle_model_key'):
                    generation=live.get('vehicle_model_generation')
                    source='Reference-based vehicle' if live.get('anna_baseline') else 'PI/drivetrain defaults'
                    label=f"{self._telemetry_car_label(live['vehicle_model_key'])} · {source}"
                if self.model_text.get()!=label:self.model_text.set(label)
            recent=time.perf_counter_ns()-self._display_stamp<500_000_000
            if not recent and not live:self.track_map._car=None
            if self._map_mode.get()=='live' or (self.overlay and self.overlay.visible):
                self._refresh_drive_map(None if recent else live)
            if self.backend.recording():self.status.set('Recording reference laps')
            elif self.backend.driving():self.status.set('APEX driving')
    def _close(self):
        if self._closed:return
        for key,job in list(self._slider_jobs.items()):
            self.after_cancel(job)
            self._save_slider(key)
        self._closed=True
        self.backend.shutdown()
        self.destroy()


def launch(page='Drive'):
    studio=ApexStudio()
    if page!='Drive':studio.show(page)
    studio.mainloop()

if __name__=='__main__':
    import argparse
    parser=argparse.ArgumentParser()
    parser.add_argument('--page',choices=('Drive','Vehicles','Tracks','Import / Export'),default='Drive')
    launch(parser.parse_args().page)
