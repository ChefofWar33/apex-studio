"""Lightweight Tkinter Drive-tab map, using only telemetry and XYZ geometry.

No video, camera calibration, external map assets, or GUI dependencies beyond Tk.
"""
from __future__ import annotations
import csv, json, math, time
from pathlib import Path
import tkinter as tk
from tkinter import messagebox, ttk
from .paths import DATA
from .v5_collision_history import recover_marker_steps
from .v5_sectors import COLORS,COUNT,CURRENT_SLIDERS,DRIVE_SLIDERS,SLIDER_NAMES,SectorTiming,latest_session,reference_timing,split_durations,rank_split,peak_summary,load_means,line_distances,line_stats,speed_summary
from .v5_control import slider_percent
from .v5_sectors import ManualSectorTiming,finite_value
from .v5_track_awareness import atomic_json,checkpoint_controls_path,read_controls,visible_waypoints,migrate_sector_controls,remap_sector_layout,sector_line_settings,current_auto_margins,margin_checkpoint_ids
import numpy as np
import hashlib
from .v5_sector_layout import VERSION as SECTOR_LAYOUT_VERSION,sector_ends,sector_number
from .v5_track import ReferencePath, circuit_turns, checkpoint_offsets, MAX_CHECKPOINT_MARGIN_M
from .v5_track_surface import TrackSurface
from .v5_wheel_slip import ReferenceWheelSlip, SESSION_FILE as WHEEL_SLIP_SESSION, WHEELS, read_vehicle_evidence
from .v5_vehicle import vehicle_dir, vehicle_key

LAP_COLOR='#ffab55'
BG='#101d2d';PATH='#56baff';GATE='#e8c77b';CAR='#79b9fa';MUTED='#a2b3c3'

def _error_palette():
    stops=[(1.,COLORS['ahead of best lap']),
           (2.,COLORS['slower']),(3.,'#ff5858')]
    distances,colors=zip(*stops)
    rgb=np.array([list(bytes.fromhex(color[1:])) for color in colors])
    channels=[np.interp(np.arange(31)/10,distances,channel) for channel in rgb.T]
    return tuple('#'+bytes(row).hex() for row in np.rint(channels).T.astype('uint8'))+(MUTED,)

ERROR_COLORS=_error_palette()

def error_color(error):
    return MUTED if error is None else ERROR_COLORS[int(min(3.,abs(error))*10)]


def lap_time(ms):
    return f'{ms//60000}:{ms//1000%60:02d}.{ms%1000:03d}'


def comparison_color(gain,positive_color):
    if gain is None or gain==0:return MUTED
    return COLORS[positive_color] if gain>0 else COLORS['slower']


def smooth_sector_margins(stations,curvature,gates,closed,controls,mode,metres=1.,protected=()):
    """Set lateral offsets only at the fixed positions of the draggable arrows."""
    sign={'inward':1,'outward':-1}[mode]
    limit=min(MAX_CHECKPOINT_MARGIN_M,max(0.,metres))
    result={k:v for k,v in controls.items() if not k.startswith('mini_')}
    count=len(gates)-1
    def offset_at(station):
        # Average over a short physical distance so a single noisy sample cannot steer a handle.
        samples=station+np.arange(-6.,7.,2.)
        if closed:samples=samples%gates[-1]
        bend=float(np.mean(np.interp(samples,stations[:len(curvature)],curvature)))
        if abs(bend)<.003:return 0.
        return sign*math.copysign(round(limit*min(1.,72.*abs(bend)),2),bend)

    for mini,(start,end) in enumerate(zip(gates,gates[1:]),1):
        key=f'mini_{mini}'
        if key in protected:continue
        # A fresh manual margin is anchored at the mini-sector midpoint.
        margin=offset_at((start+end)/2)
        settings={}
        if margin:
            settings.update(margin_m=abs(margin),direction='left' if margin>0 else 'right')
        if mini<count or closed:
            neighbor=f'mini_{mini%count+1}'
            if neighbor not in protected:
                join=offset_at(end)
                if join:settings['exit_join_m']=join
        if settings:result[key]={**settings,'smooth_mode':mode}
    return result


class ReplayInputBar(tk.Frame):
    width_px=70

    def __init__(self,parent,color,steering):
        super().__init__(parent,bg=BG)
        self.steering=steering
        self.percent=None
        self.label=tk.Label(self,text='—',font=('Consolas',9),bg=BG,fg=color)
        self.label.pack()
        self.bar=tk.Canvas(self,width=self.width_px,height=8,bg='#304053',bd=0,highlightthickness=0)
        self.bar.pack(pady=(0,3))
        self.fill=self.bar.create_rectangle(0,0,0,8,fill=color,outline='',state='hidden')
        if steering:self.bar.create_line(self.width_px/2,0,self.width_px/2,8,fill='white')

    def set_value(self,value):
        pct=None
        if value is not None and math.isfinite(value):
            pct=round(100*min(1.,max(-1. if self.steering else 0.,value)))
        if pct==self.percent:return
        self.percent=pct
        direction=(' L' if pct<0 else ' R') if self.steering and pct else ''
        self.label.configure(text='—' if pct is None else f'{abs(pct)}%{direction}')
        if not pct:
            self.bar.itemconfigure(self.fill,state='hidden')
            return
        start=self.width_px/2 if self.steering else 0
        end=start+(self.width_px-start)*pct/100
        self.bar.coords(self.fill,min(start,end),0,max(start,end),8)
        self.bar.itemconfigure(self.fill,state='normal')


from .v5_margin_editor import MarginEditor, number


from .v5_map_lines import MapLineControls


class WheelSlipDisplay(tk.Canvas):
    """Compact per-tyre physical longitudinal or normalized lateral slip."""
    def __init__(self,parent,*,lateral=False):
        self.lateral=lateral
        width=94 if lateral else 82
        super().__init__(parent,width=width,height=94,bg=BG,bd=0,highlightthickness=0)
        self._readings=[];self._averages=[];self._values=None
        self.create_text(width/2,7,text='Lateral (norm)' if lateral else 'Longitudinal',
                         font=('Consolas',7),fill=MUTED)
        cell=(width-4)/2
        for i,wheel in enumerate(WHEELS):
            x=2+(i%2)*cell;y=16+(i//2)*38
            body=self.create_rectangle(x,y,x+cell-2,y+25,fill='#24364b',outline=MUTED,width=1)
            self.create_text(x+(cell-2)/2,y+6,text=wheel.upper(),font=('Consolas',6),fill=MUTED)
            text=self.create_text(x+(cell-2)/2,y+17,text='—',font=('Consolas',8 if lateral else 7),fill=MUTED)
            self._readings.append((body,text))
        for y in (47,85):
            self._averages.append(self.create_text(width/2,y,text='—',font=('Consolas',7),fill=MUTED))

    def set_values(self,values):
        values=tuple(finite_value(v) for v in values)
        lateral=getattr(self,'lateral',False)
        averages=tuple(((abs(left)+abs(right)) if lateral else (left+right))/2.
                       if left is not None and right is not None else None
                       for left,right in (values[:2],values[2:4]))
        values=(*values,*averages)
        formatted=tuple('—' if v is None else f'{v:+.2f}' if lateral else
                        f'{100*v:+.0f}%' if abs(v)>=1. else f'{100*v:+.1f}%' for v in values)
        if formatted==self._values:return
        self._values=formatted
        for (body,text),value,label in zip(self._readings,values,formatted):
            color=MUTED if value is None else '#ff5858' if abs(value)>=(1. if lateral else .30) else '#e8c77b' if abs(value)>=(.75 if lateral else .15) else '#79d49b'
            self.itemconfigure(body,outline=color)
            self.itemconfigure(text,text=label,fill=color)
        for axle,text,value,label in zip(('F','R'),self._averages,values[4:],formatted[4:]):
            color=MUTED if value is None else '#ff5858' if abs(value)>=(1. if lateral else .30) else '#e8c77b' if abs(value)>=(.75 if lateral else .15) else '#79d49b'
            self.itemconfigure(text,text=f'{axle} avg '+(f'|{value:.2f}|' if lateral and value is not None else label),fill=color)


class TrackMapView(MapLineControls, MarginEditor, tk.Frame):
    historical=False

    def __init__(self,parent,*,historical=False):
        super().__init__(parent,bg=BG)
        self.historical=historical
        header=tk.Frame(self,bg=BG)
        header.pack(fill='x',padx=12,pady=4)
        self._lap_choice=tk.StringVar(value='Latest lap')
        self._lap_picker=ttk.Combobox(header,textvariable=self._lap_choice,state='readonly',width=45,
                                     values=('Fastest lap','Latest lap'))
        self._lap_picker.pack(side='left')
        self._lap_picker.bind('<<ComboboxSelected>>',lambda _:self._refresh_lap())
        self._settings_button=ttk.Button(header,text='Lap settings',command=self._show_lap_settings,state='disabled')
        self._settings_button.pack(side='left',padx=6)
        margins=tk.Frame(self,bg=BG)
        if not historical:margins.pack(fill='x',padx=12,pady=2)
        self._locked=tk.BooleanVar(value=False)
        self._lock_button=ttk.Checkbutton(margins,text='Lock racing line',variable=self._locked,command=self._toggle_margin_lock,state='disabled')
        self._lock_button.pack(side='left')
        self._auto_margins=tk.BooleanVar(value=True)
        self._auto_margin_button=ttk.Checkbutton(margins,text='Auto racing line adjustment',
            variable=self._auto_margins,command=self._toggle_auto_margins,state='disabled')
        self._auto_margin_button.pack(side='left',padx=6)
        self._smooth_button=ttk.Button(margins,text='Smooth racing line',command=lambda:self._smooth_reference('inward'))
        self._smooth_button.pack(side='left')
        self._delete_margins=ttk.Button(margins,text='Delete all racing line adjustments (including auto)',command=self._clear_margins,state='disabled')
        self._delete_margins.pack(side='left',padx=(6,0))
        if historical:
            for widget in header.pack_slaves():widget.pack_forget()
        self._lap_time=tk.StringVar(value='Lap time  —')
        self._last_lap_time=tk.StringVar()
        timers=tk.Frame(header,bg=BG)
        timers.pack(side='right')
        self._lap_time_label=tk.Label(timers,textvariable=self._lap_time,bg=BG,fg='white',font=('Segoe UI',12,'bold'))
        self._lap_time_label.pack(side='left')
        tk.Label(timers,textvariable=self._last_lap_time,bg=BG,fg='white',
                 font=('Segoe UI',12,'bold')).pack(side='left')
        readout=tk.Frame(self,bg=BG)
        readout.pack(fill='x',padx=12)
        heading=tk.Frame(readout,bg=BG)
        heading.pack(anchor='e')
        self._mini_heading=tk.StringVar()
        title=tk.Label(heading,textvariable=self._mini_heading,bg=BG,fg='white',font=('Segoe UI',10))
        title.pack(side='left')
        self._grip_info=tk.StringVar()
        grip_label=tk.Label(readout,textvariable=self._grip_info,bg=BG,fg=PATH,font=('Segoe UI',9),height=2,anchor='e',justify='right')
        grip_label.pack(anchor='e')
        self._surface_info=tk.StringVar()
        surface_label=tk.Label(readout,textvariable=self._surface_info,bg=BG,fg=MUTED,font=('Segoe UI',9))
        surface_label.pack(anchor='e')
        self._surface=None
        self._timing_labels=[]
        for _ in range(2):
            label=tk.Label(readout,bg=BG,font=('Segoe UI',10),pady=0)
            label.pack(anchor='e')
            self._timing_labels.append(label)
        metrics=tk.Frame(readout,bg=BG);metrics.pack(fill='x')
        inputs=tk.Frame(metrics,bg=BG);inputs.pack(side='left',anchor='n')
        self._input_columns=[]
        for r,label in enumerate(('Steering','Throttle','Brake','Actual km/h','Target km/h','Speed error km/h','Gear','Current error (m)'),1):
            tk.Label(inputs,text=label,bg=BG,fg='white').grid(row=r,column=0,sticky='w')
        for col,(label,color) in enumerate((('Reference','white'),('Lap',LAP_COLOR)) if historical else (('Live',PATH),),1):
            tk.Label(inputs,text=label,bg=BG,fg=color).grid(row=0,column=col,padx=1)
            values=[]
            for r in range(1,4):
                bar=ReplayInputBar(inputs,color,steering=r==1)
                bar.grid(row=r,column=col,padx=1)
                values.append(bar)
            readings=[]
            for r in (4,5,6,7,8):
                reading=tk.StringVar(value='—')
                tk.Label(inputs,textvariable=reading,font=('Consolas',9),bg=BG,fg=color,width=14 if r==6 else 0).grid(row=r,column=col)
                readings.append(reading)
            slip_panel=tk.Frame(inputs,bg=BG)
            slip_panel.grid(row=9,column=col,padx=1,pady=(5,0))
            tyres=WheelSlipDisplay(slip_panel);tyres.pack(side='left',anchor='n',padx=(0,3))
            lateral=WheelSlipDisplay(slip_panel,lateral=True);lateral.pack(side='left',anchor='n')
            self._input_columns.append((values,*readings,tyres,lateral))
        tk.Label(inputs,text='Tyre slip\n− lock / + spin\nLateral: norm',font=('Segoe UI',8),bg=BG,fg=MUTED).grid(row=9,column=0,sticky='w')
        performance=tk.Text(metrics,bg=BG,fg='white',font=('Consolas',9),height=16,width=51,
                            relief='flat',highlightthickness=0,wrap='none',state='disabled',takefocus=False)
        performance.pack(side='right',anchor='n')
        self._performance=performance
        self._table_rows=None
        for color in (*COLORS.values(),*ERROR_COLORS):
            performance.tag_configure(color,foreground=color)
        # Reserve the populated layout at the current font size and display scale.
        heading_height=title.winfo_reqheight()+grip_label.winfo_reqheight()+surface_label.winfo_reqheight()
        metrics_height=performance.winfo_reqheight()
        inputs.update_idletasks()
        metrics_height=max(metrics_height,inputs.winfo_reqheight())
        readout.configure(height=heading_height+sum(w.winfo_reqheight() for w in self._timing_labels)+metrics_height)
        readout.pack_propagate(False)
        self._lap_loads={}
        self._lap_speeds={}
        self._lap_errors={}
        self._session_clock=None
        self._benchmark=None
        self._previous_clock=None
        self._previous_ready=False
        self._live_clock=None
        self._sector_grip_live=None
        self._lap_speed_trial_live=None
        self._archive_ready=False
        self.canvas=tk.Canvas(self,height=360,bg=BG,highlightthickness=0)
        link_style=dict(relief='flat',bd=0,padx=4,pady=1,bg=BG,fg=PATH,cursor='hand2',
                        activebackground=BG,activeforeground='white',font=('Segoe UI',9,'underline'))
        self._margin_link=tk.Button(self.canvas,command=lambda:self._edit_mini(self._zoomed_mini),**link_style)
        self._boundary_owners=[None,None]
        self._boundary_links=[tk.Button(self.canvas,**link_style,
            command=lambda i=i:self._edit_mini(self._zoomed_mini,self._boundary_owners[i])) for i in range(2)]
        self.canvas.pack(fill='both',expand=True)
        self.mode='fit'
        self._route_key=None
        self.manual_clock=None
        self._manual_route=None
        self._line=np.empty((0,2))
        self._zoomed_mini=None
        self._flash_timer=None
        self._flash_visible=True
        self._data_key=None
        self._events={'walls':[], 'checkpoint_recovery_waypoints':[]}
        self._car=None
        self._car_items=None
        self._show_sector_lines=tk.BooleanVar(value=False)
        self._show_reference=tk.BooleanVar(value=True)
        self._show_non_adjusted=tk.BooleanVar(value=False)
        self._show_actual=tk.BooleanVar(value=False)
        self._lap_trace=[]
        self._display_lap=None
        self._completed_ms=None
        self._reference_ms=None
        self._splits={}
        self._reference_splits={}
        self._note=tk.StringVar(value='Waiting for reference geometry')
        footer=tk.Frame(self,bg=BG)
        footer.pack(fill='x',pady=(5,1))
        tk.Label(footer,textvariable=self._note,bg=BG,fg=MUTED,
                 font=('Segoe UI',9)).pack(side='left',padx=8)
        tk.Button(footer,text='Full circuit / Follow car',command=self._toggle,
                  font=('Segoe UI',9),bg='#294158',fg='white',relief='flat',padx=9,pady=5,
                  activebackground='#36566e').pack(side='right',padx=8)
        legend=tk.Frame(self,bg=BG)
        legend.pack(fill='x',padx=8,pady=2)
        for collision,title in ((False,'Checkpoint miss detected'),(True,'Collision detected')):
            item=tk.Frame(legend,bg=BG)
            item.pack(side='left',padx=(0,16))
            icon=tk.Canvas(item,width=20,height=20,bg=BG,highlightthickness=0)
            icon.pack(side='left')
            if collision:
                icon.create_text(10,10,text='💥',fill='#ff866c',font=('Segoe UI Emoji',12))
            else:
                icon.create_oval(5,5,15,15,fill=GATE,outline='white',width=1)
            tk.Label(item,text=title,bg=BG,fg=MUTED,font=('Segoe UI',9)).pack(side='left',padx=(2,0))
            for widget in (item,*item.winfo_children()):
                widget.bind('<Button-3>',lambda event,collision=collision:self._legend_menu(event,collision))
        line_controls=tk.Frame(self,bg=BG)
        line_controls.pack(fill='x',padx=8)
        self._line_controls_row=line_controls
        if historical:
            self._reference_car_visible=tk.BooleanVar(value=True)
            self._current_car_visible=tk.BooleanVar(value=True)
            replay_row=tk.Frame(self,bg=BG);replay_row.pack(fill='x',padx=8)
            self._replay_button=ttk.Button(replay_row,text='Play replay',command=self._toggle_replay,state='disabled')
            self._replay_stop_button=ttk.Button(replay_row,text='Stop replay',command=self._reset_replay,state='disabled')
            self._replay_stop_button.pack(side='left',padx=8)
            self._replay_button.pack(side='left',padx=(0,8))
            self._replay_rate=1.
            speed=ttk.Combobox(replay_row,values=('1×','½×','¼×','⅒×','1/60×'),state='readonly',width=6)
            speed.current(0)
            speed.pack(side='left',padx=(0,8))
            speed.bind('<<ComboboxSelected>>',lambda event:self._set_replay_rate((1.,.5,.25,.1,1./60.)[speed.current()]))
            self._replay_time=tk.StringVar()
            tk.Label(replay_row,textvariable=self._replay_time,bg=BG,fg='white').pack(side='left')
            self._scrub_value=tk.DoubleVar(value=0.)
            self._scrubber=ttk.Scale(replay_row,from_=0,to=1,variable=self._scrub_value,
                                     command=self._seek_replay,state='disabled')
            self._scrubber.pack(side='left',fill='x',expand=True,padx=8)
            self._replay_readout=None
            self._replay_timer=None
            self._replay_elapsed=0.
            self._replay_frames=()
            self._step_bindings={}
            for key,direction in (('<Left>',-1),('<Right>',1)):
                def step(event,delta=direction):
                    if event.widget.winfo_class() in ('TCombobox','TEntry','Entry','Text'):return
                    return self._step_replay(delta)
                self._step_bindings[key]=self.winfo_toplevel().bind(key,step,add='+')
                # Handle the scrubber before Tk's default scale key binding.
                self._scrubber.bind(key,step)
        self._build_line_controls(line_controls)
        self._timing_bar=tk.Canvas(self,height=64,bg=BG,highlightthickness=0)
        self._timing_bar.pack(fill='x')
        self._timing_bar.bind('<Configure>',lambda event:self.redraw())
        self._mini_hover=None
        self._map_hover=None
        self._timing_bar.bind('<Motion>',self._inspect_mini)
        self._timing_bar.bind('<Button-1>',lambda event:self._zoom_mini(self._bar_mini(event)))
        self._timing_bar.bind('<Button-3>',lambda event:self._edit_mini(self._bar_mini(event)))
        self._timing_bar.bind('<Leave>',lambda e:self._inspect_mini(None))
        self.canvas.bind('<Configure>',lambda e:self.redraw())
        self._pointer=None
        self.canvas.bind('<Motion>',self._inspect_station)
        self._margin_drag=None
        self.canvas.bind('<ButtonPress-3>',self._start_margin_drag)
        self.canvas.bind('<B3-Motion>',self._move_margin_drag)
        self.canvas.bind('<ButtonRelease-3>',self._end_margin_drag)
        self.canvas.bind('<Button-1>',self._zoom_from_map)
        self.canvas.bind('<Leave>',lambda e:self._inspect_station(None))

    def _toggle(self):
        self.mode='fit' if self._zoomed_mini else ('follow' if self.mode=='fit' else 'fit')
        self._zoomed_mini=None
        if self.historical and self._replay_frames:self._set_replay_range()
        self.redraw()

    def _load_geometry(self,reference_csv):
        path=Path(reference_csv)
        if not path.is_file():return
        key=(str(path.resolve()),path.stat().st_mtime_ns)
        if key==self._route_key:return
        if path.name=='reference_geometry.csv':
            session_file=path.parent/'session.json'
            self._reference_file=Path(json.loads(session_file.read_text(encoding='utf8')).get('reference_file','')) if session_file.is_file() else None
            context=json.loads((path.parent/'reference_context.json').read_text(encoding='utf8'))
            reference_key=context['source_file_sha256'][:20]
            self._length=context['length_m']
            self._closed=context['closed']
            gates=context.get('sector_gates_m')
            crossings=context.get('reference_gate_times_s',[])
            reference_loads={int(k):v for k,v in context.get('reference_loads',{}).items()}
            reference_speeds={int(k):v for k,v in context.get('reference_speeds',{}).items()}
            if (context.get('sector_layout_version')!=SECTOR_LAYOUT_VERSION and self._reference_file
                    and self._reference_file.is_file()):
                # Recompute old timing data from positions using the shared
                # geometry layout; never reinterpret saved split numbers.
                reference_loads,reference_speeds={},{}
                gates,crossings=reference_timing(self._reference_file,self._length,
                                                loads=reference_loads,speeds=reference_speeds)
            if not crossings or not reference_loads or not reference_speeds:
                session_file=path.parent/'session.json'
                original=Path(json.loads(session_file.read_text(encoding='utf8')).get('reference_file','')) if session_file.is_file() else None
                if original and original.is_file() and hashlib.sha256(original.read_bytes()).hexdigest()[:20]==reference_key:
                    reference_loads,reference_speeds={},{}
                    gates,crossings=reference_timing(original,self._length,gates,reference_loads,reference_speeds)
                elif gates is None:
                    gates=np.linspace(0.,self._length,COUNT+1).tolist()
            points=[];stations=[];headings=[];curvature=[]
            surface_rows=[]
            with path.open('r',encoding='utf8',newline='') as f:
                for row in csv.DictReader(f):
                    try:
                        x,z,station,heading=map(float,(row['x'],row['z'],row['s_m'],row['heading_rad']))
                        k=float(row['curvature_m_inv'])
                        points.append((x,z));stations.append(station);headings.append(heading);curvature.append(k)
                        surface_rows.append(row)
                    except (ValueError,KeyError,TypeError):pass
            self._stations=np.asarray(stations)
            self._normals=np.column_stack((-np.sin(headings),np.cos(headings)))
            saved_surface=bool(surface_rows and 'grade_percent' in surface_rows[0])
            if ((not saved_surface or context.get('surface_version',1)<TrackSurface.version)
                  and self._reference_file and self._reference_file.is_file()
                  and hashlib.sha256(self._reference_file.read_bytes()).hexdigest()==context['source_file_sha256']):
                self._surface=ReferencePath(self._reference_file).surface
            elif saved_surface:self._surface=TrackSurface.from_snapshot(surface_rows)
            elif len(surface_rows)>=2:
                xyz=np.array([(p[0],float(r.get('y') or 0.),p[1]) for p,r in zip(points,surface_rows)])
                self._surface=TrackSurface.from_reference(self._stations,self._stations,xyz,surface_rows)
            else:self._surface=None
        else:
            self._reference_file=path
            reference_key=hashlib.sha256(path.read_bytes()).hexdigest()[:20]
            route=ReferencePath(path)
            self._surface=route.surface
            self._length,self._closed=route.length,route.closed
            reference_loads,reference_speeds={},{}
            gates,crossings=reference_timing(path,self._length,loads=reference_loads,speeds=reference_speeds)
            self._stations,self._normals=route.s,route.source_normals
            curvature=np.r_[route.curv,route.curv[-1]]
            points=[(float(p[0]),float(p[2])) for p in route.xyz]
        if len(points)>=2:
            self._sector_grip_live=None
            self._manual_route=None if path.name=='reference_geometry.csv' else route
            if getattr(self,'_manual_reference_key',None)!=reference_key:self.manual_clock=None
            self._manual_reference_key=reference_key
            self._timing=SectorTiming(gates)
            self._legacy_sector_gates=(reference_timing(self._reference_file,self._length,legacy=True)[0]
                if self._reference_file and self._reference_file.is_file() else gates)
            self._reference_splits=split_durations(crossings)
            self._reference_ms=round(1000*(crossings[-1]-crossings[0])) if len(crossings)==len(gates) else None
            self._reference_loads=reference_loads
            self._reference_speeds=reference_speeds
            self._timing_run=path.parent if path.name=='reference_geometry.csv' else None
            self._live_clock=self._timing if self._timing_run else None
            self._archive_run=None if self.historical else latest_session(
                DATA/'sessions',reference_key,exclude=self._timing_run,before=self._timing_run)
            self._benchmark=SectorTiming(gates) if self._archive_run else None
            self._previous_run=(latest_session(DATA/'sessions',reference_key,before=self._archive_run)
                                if self._archive_run and not self._timing_run else None)
            self._previous_clock=SectorTiming(gates) if self._previous_run else None
            self._previous_ready=False
            self._archive_ready=False
            self._display_lap=None
            self._splits={}
            self._source=np.asarray(points)
            self._curvature=np.asarray(curvature)
            self._geometry_turns=circuit_turns(self._stations,curvature,self._length,self._closed)
            self._controls_file=checkpoint_controls_path(DATA/'tracks',reference_key)
            self._map_stamp=None
            self._saved_margins={}
            if self._reference_file and self._reference_file.is_file() and self._reference_file.with_suffix('.json').is_file():
                meta=json.loads(self._reference_file.with_suffix('.json').read_text(encoding='utf-8-sig'))
                self._saved_margins=meta.get('saved_margins',{})
            self._raw_map={'checkpoint_recovery_waypoints':[],
                           'auto_margins':self._saved_margins.get('auto_margins',{}),
                           'auto_margin_generation':self._saved_margins.get('controls',{}).get('auto_margin_generation',0)}
            persistent=DATA/'tracks'/(reference_key+'.json')
            if persistent.is_file():
                self._raw_map=json.loads(persistent.read_text(encoding='utf8'))
            recover_marker_steps(self._raw_map,DATA/'sessions',reference_key)
            self._turns=self._geometry_turns
            controls=self._read_margin_controls(self._controls_file)
            if not self.historical:
                controls=migrate_sector_controls(self._controls_file,controls,self._raw_map,
                    gates,self._turns,self._stations,self._curvature,self._length,self._closed,
                    previous_gates=self._legacy_sector_gates)
            self._set_line(controls)
            self._zoomed_mini=None
            self._route_key=key
            self._data_key=None
            self._events={'walls':[], 'checkpoint_recovery_waypoints':[]}

    def show_saved_laps(self,reference,selected_lap):
        self._stop_replay()
        self._replay_button.configure(state='disabled')
        self._replay_stop_button.configure(state='disabled')
        self._replay_readout=None
        self._scrubber.configure(state='disabled')
        self._load_geometry(reference)
        if self._route_key is None or self._route_key[0]!=str(Path(reference).resolve()):
            raise ValueError('No usable circuit geometry')
        self._load_events(DATA/'tracks'/(self._manual_reference_key+'.json'))
        def read(lap):
            clock=SectorTiming(self._timing.gates)
            state={};last_s=None;frames=[]
            number=lap['meta'].get('lap_no',lap['id'])
            car=(lap['car'],lap['pi'],lap['meta'].get('drivetrain'))
            slip_reference=ReferenceWheelSlip.from_evidence(read_vehicle_evidence(vehicle_dir(*car)))
            session=str(lap['meta'].get('recording_session',''))
            if session.startswith('apex5_') and all(c.isdigit() or c=='_' for c in session[6:]):
                folder=DATA/'sessions'/session[6:]
                try:
                    if (folder/WHEEL_SLIP_SESSION).is_file():
                        by_car=json.loads((folder/WHEEL_SLIP_SESSION).read_bytes())
                        slip_reference=ReferenceWheelSlip.from_evidence(by_car.get(vehicle_key(*car),{}))
                    else:
                        evidence=json.loads((folder/'wheel_slip_reference.json').read_bytes())
                        legacy=ReferenceWheelSlip(DATA/'laps'/'reference'/
                                                  (str(lap['meta'].get('reference_id','missing'))+'.csv'))
                        slip_reference=ReferenceWheelSlip.from_evidence(evidence,legacy)
                except (OSError,ValueError,TypeError):pass
            with Path(lap['path']).open(encoding='utf-8-sig',newline='') as f:
                reader=csv.DictReader(f)
                targets={}
                if 'target_kmh' not in (reader.fieldnames or ()):
                    session=str(lap['meta'].get('recording_session',''))
                    if session.startswith('apex5_') and all(c.isdigit() or c=='_' for c in session[6:]):
                        log=DATA/'sessions'/session[6:]/'drive.csv'
                        if log.is_file():
                            stamp=(str(log),log.stat().st_size)
                            if getattr(self,'_target_log_stamp',None)!=stamp:
                                with log.open(encoding='utf-8-sig',newline='') as source:
                                    self._archived_targets={r['output_end_ns']:r['target_kmh'] for r in csv.DictReader(source)
                                        if r.get('controller_state')=='TRACK' and r.get('output_end_ns') and r.get('target_kmh')}
                                self._target_log_stamp=stamp
                            targets=self._archived_targets
                for row in reader:
                    target=finite_value(row.get('target_kmh',targets.get(row.get('command_monotonic_ns'))))
                    t=finite_value(row.get('lap_t',row.get('cur_lap_time')))
                    x=finite_value(row.get('x',row.get('pos_x')));z=finite_value(row.get('z',row.get('pos_z')))
                    if None in (t,x,z) or (last_s is not None and t<=clock.elapsed):continue
                    fix=self._manual_route.locate(x,0,z,last_s)
                    station=fix.s
                    if last_s is None and station>self._length-8:station=0.
                    error=fix.lateral_m-float(np.interp(fix.s,self._stations,self._offsets))
                    speed=finite_value(row.get('speed_kmh'))
                    if speed is None:speed=finite_value(row.get('speed_mps'),1/3.6)
                    clock.sample(number,t,station,round(t*1000),lap['car'],False,position=(x,z),speed=speed,target_speed=target,
                                 loads=(finite_value(row.get('az'),9.80665),finite_value(row.get('ax'),9.80665)),line_error=error)
                    clock.record_grip(number,station,row.get('mini_sector_grip_offset_g'))
                    state={'speed_kmh':round(speed,1) if speed is not None else None,'gear':row.get('gear'),
                           'line_error_m':round(error,2),'target_kmh':target,
                           'position':(x,z,fix.tangent_rad)}
                    # Monotone progress indexes each lap's first crossing of the same physical gate.
                    progress=max(frames[-1][7],station) if frames else station
                    if frames and frames[-1][7]>self._length-8 and station<8:progress=self._length
                    mini=self._mini_at_station(progress)
                    clock.record_speed_adjustment(number,progress,row.get('mini_sector_speed_percent'),row.get('mini_sector_speed_best_percent'),row.get('mini_sector_speed_effective_percent'),row.get('mini_sector_speed_base_percent'))
                    accel,decel,lateral=load_means(clock.loads,mini)
                    entry,minimum,_=speed_summary(clock.speeds,mini)
                    errors=clock.line_errors.get(mini)
                    longitudinal=finite_value(row.get('az'),9.80665)
                    lateral_g=finite_value(row.get('ax'),9.80665)
                    slip=slip_reference.recorded(row)
                    frames.append((t,x,z,speed,finite_value(row.get('gear')),error,state['target_kmh'],progress,mini,
                                   accel,decel,lateral,entry,minimum,speed,
                                   errors.total/errors.count if errors and errors.count else None,
                                   errors.peak if errors else None,*self._recorded_inputs(row),
                                   *peak_summary(clock.loads,clock.speeds,mini),
                                   max(0.,longitudinal) if longitudinal is not None else None,
                                   max(0.,-longitudinal) if longitudinal is not None else None,
                                   abs(lateral_g) if lateral_g is not None else None,
                                   *(slip['derived_slip_'+wheel] for wheel in WHEELS),
                                   *(finite_value(row.get('slip_angle_'+wheel)) for wheel in WHEELS)))
                    last_s=station
            if not state:raise ValueError('No recorded positions')
            if clock.valid and last_s>=self._length-8 and lap['duration_s']>=clock.elapsed:
                clock._finish(lap['duration_s'])
            clock.best_lap_number=number;clock.best_lap_ms=round(lap['duration_s']*1000)
            clock.best_lap_splits={key:value for key,(value,_) in clock.results.items()}
            clock.best_loads,clock.best_speeds,clock.best_line_errors=clock.loads,clock.speeds,clock.line_errors
            return clock,state,np.asarray(frames,dtype=float)
        # Reuse the two selected recordings when one selector changes.
        cache=getattr(self,'_saved_pair',{})
        pair={}
        ref_meta=self._manual_route.meta
        ref_item={'path':reference,'id':Path(reference).stem,'meta':ref_meta,'duration_s':float(ref_meta.get('elapsed') or 0),
                  'car':int(ref_meta.get('car_ordinal') or 0),'pi':int(ref_meta.get('car_pi') or 0)}
        for item in (selected_lap,ref_item):
            path=Path(item['path'])
            key=(self._route_key,self._data_key,str(path),path.stat().st_mtime_ns)
            pair[key]=pair.get(key) or cache.get(key) or read(item)
            if item is selected_lap:lap,state,lap_frames=pair[key]
            if item is ref_item:
                reference_clock,_,self._reference_frames=pair[key]
                self._reference_errors=pair[key][0].line_errors
        self._saved_pair=pair
        self._lap_trace=lap.trace
        self._replay_frames=(lap_frames,)
        self._full_ranges=((0.,max(selected_lap['duration_s'],lap_frames[-1,0])),)
        self._reference_position=self._reference_frames[-1,1:3]
        self._selected_lap_clock=lap
        self._benchmark=self._session_clock=reference_clock
        self._archive_ready=True
        self._lap_errors,self._lap_speeds,self._lap_loads=lap.line_errors,lap.speeds,lap.loads
        self._display_lap,self._completed_ms=lap.best_lap_number,lap.best_lap_ms
        self._record_car=(selected_lap.get('car'),selected_lap.get('pi'),selected_lap.get('meta',{}).get('drivetrain'))
        records=self._record_times(self._record_car)
        self._splits={k:(v,rank_split(k,v,self._reference_splits,self._reference_splits,personal_best=records)) for k,v in lap.best_lap_splits.items()}
        self._display_lap_invalid=selected_lap['meta'].get('valid') is False
        marker='  💥' if self._display_lap_invalid else ''
        self._lap_time.set(f'Lap {self._display_lap}  ·  {lap_time(self._completed_ms)}'+marker)
        self._lap_time_label.configure(fg='white')
        self._note.set('Reference lap · '+lap_time(self._reference_ms) if self._reference_ms is not None else 'Reference lap')
        self._car=state['position']
        self._set_replay_range(initial=self._zoomed_mini is None)
        if self._zoomed_mini is None:
            for column,frames in zip(self._input_columns,(self._reference_frames,*self._replay_frames)):
                self._display_inputs(column,frames[-1])
        self.redraw()

    def _stop_replay(self):
        if self._replay_timer is not None:
            self.after_cancel(self._replay_timer)
            self._replay_timer=None

    def _reset_replay(self):
        self._stop_replay()
        self._replay_button.configure(text='Play replay')
        self._seek_replay(0.)

    def _set_replay_range(self,initial=False):
        self._stop_replay()
        mini=self._zoomed_mini
        self._ranges=self._full_ranges
        self._reference_range=(0.,self._reference_frames[-1,0])
        if mini:
            gates=self._timing.gates[mini-1:mini+1]
            self._ranges=[tuple(np.interp(gates,f[:,7],f[:,0])) for f in self._replay_frames]
            self._reference_range=tuple(np.interp(gates,self._reference_frames[:,7],self._reference_frames[:,0]))
        self._replay_duration=max(end-start for start,end in self._ranges)
        self._replay_label='Play replay'
        available=all(end>start for start,end in self._ranges)
        if not available:
            self._replay_label='Sector unavailable'
            self._replay_duration=0.
        # Merge the three recordings on the replay clock so a shift or brake
        # input between another car's frames is reachable with a single step.
        times=[[0.,self._replay_duration]]
        for frames,(start,end) in zip((self._reference_frames,*self._replay_frames),
                                      (self._reference_range,*self._ranges)):
            stamps=frames[:,0]
            first=stamps.searchsorted(start)
            last=stamps.searchsorted(min(end,start+self._replay_duration),side='right')
            times.append(stamps[first:last]-start)
        self._step_times=np.unique(np.concatenate(times))
        self._replay_button.configure(text=self._replay_label,state='normal' if available else 'disabled')
        self._replay_stop_button.configure(state='normal' if available else 'disabled')
        self._scrubber.configure(to=max(.001,self._replay_duration),state='normal' if available else 'disabled')
        self._replay_elapsed=self._replay_duration if initial else 0.
        self._scrub_value.set(self._replay_elapsed)
        self._replay_time.set(lap_time(round(self._replay_elapsed*1000)))
        if not initial and available:
            self._render_replay(0.)

    def _set_replay_rate(self,rate):
        self._replay_rate=rate
        self._replay_start=time.perf_counter()-self._replay_elapsed/rate

    def _seek_replay(self,value):
        if not self._replay_frames:return
        elapsed=min(self._replay_duration,max(0.,float(value)))
        self._replay_start=time.perf_counter()-elapsed/self._replay_rate
        self._render_replay(elapsed)

    def _step_replay(self,direction):
        if (self._replay_timer is not None or not self._replay_frames or
                not self._replay_duration or not self.winfo_ismapped()):return
        times=self._step_times
        if direction>0:
            index=min(len(times)-1,times.searchsorted(self._replay_elapsed,side='right'))
        else:
            index=max(0,times.searchsorted(self._replay_elapsed,side='left')-1)
        self._seek_replay(times[index])
        return 'break'

    def _toggle_replay(self):
        if self._replay_timer is not None:
            self._stop_replay()
            self._replay_button.focus_set()
            self._replay_button.configure(text='Play replay')
            return
        if self._replay_elapsed>=self._replay_duration:self._replay_elapsed=0.
        self._replay_start=time.perf_counter()-self._replay_elapsed/self._replay_rate
        self._replay_button.configure(text='Pause replay')
        self._replay_tick()

    def _replay_tick(self):
        self._replay_timer=None
        elapsed=(time.perf_counter()-self._replay_start)*self._replay_rate
        if self._zoomed_mini:
            elapsed%=self._replay_duration
        else:
            elapsed=min(self._replay_duration,elapsed)
        self._render_replay(elapsed)
        if elapsed<self._replay_duration:self._replay_timer=self.after(16,self._replay_tick)
        else:self._replay_button.configure(text=self._replay_label)

    def _render_replay(self,elapsed):
        self._replay_elapsed=elapsed
        self._scrub_value.set(elapsed)
        positions=[]
        for index,(frames,(start,end),column) in enumerate(zip((self._reference_frames,*self._replay_frames),
                (self._reference_range,*self._ranges),self._input_columns)):
            clip_time=min(start+elapsed,end)
            i=max(0,int(np.searchsorted(frames[:,0],clip_time,side='right'))-1)
            row=frames[i];following=frames[min(i+1,len(frames)-1)]
            dt=following[0]-row[0]
            sampled=clip_time>=row[0] and (clip_time==row[0] or dt<=.5)
            self._display_inputs(column,row if sampled and (index or end>start) else None)
            fraction=max(0.,min(1.,(clip_time-row[0])/dt)) if 0<dt<=.5 else 0.
            position=row[1:3]+fraction*(following[1:3]-row[1:3])
            positions.append(position if index or (sampled and end>start) else None)
        self._reference_position,position=positions
        self.move_car(*position,0.)
        self._replay_time.set(lap_time(round(elapsed*1000)))
        station=row[7]+fraction*(following[7]-row[7])
        mini=self._zoomed_mini or self._mini_at_station(station)
        self._replay_readout=(mini,station,clip_time)
        marker='  💥' if self._display_lap_invalid else ''
        self._lap_time.set(f'Lap {self._display_lap}  ·  {lap_time(round(clip_time*1000))}'+marker)
        self._inspect_station(None)

    @staticmethod
    def _recorded_inputs(row):
        raw='pos_x' in row
        values=[]
        for key,alternate,scale in (('steering_input','steer',127),('throttle_input','accel' if raw else 'throttle',255),
                                    ('brake_input','brake',255)):
            value=finite_value(row.get(key))
            if value is None:value=finite_value(row.get(alternate),scale if raw else 1)
            values.append(value)
        return values

    @staticmethod
    def _display_inputs(column,row):
        bars,speed,target,speed_error,gear,error,tyres,lateral=column
        for bar,value in zip(bars,row[17:20] if row is not None else (None,)*3):bar.set_value(value)
        delta=row[3]-row[6] if row is not None and np.isfinite(row[3]) and np.isfinite(row[6]) else None
        delta=round(float(delta),2) if delta is not None else None
        delta_text=(f'{delta:+.2f} '+('above' if delta>0. else 'below' if delta<0. else 'on')) if delta is not None else '—'
        for label,text in ((speed,f'{row[3]:.1f}' if row is not None and np.isfinite(row[3]) else '—'),
                           (target,f'{row[6]:.1f}' if row is not None and np.isfinite(row[6]) else '—'),
                           (speed_error,delta_text),
                           (gear,str(int(row[4])) if row is not None and np.isfinite(row[4]) else '—'),
                           (error,(f'{abs(row[5]):.2f}'+(' L' if row[5]>0. else ' R' if row[5]<0. else ''))
                            if row is not None and np.isfinite(row[5]) else '—')):
            if label.get()!=text:label.set(text)
        tyres.set_values(row[27:31] if row is not None and len(row)>=31 else (None,)*4)
        lateral.set_values(row[31:35] if row is not None and len(row)>=35 else (None,)*4)

    def set_live_inputs(self,steer=None,throttle=None,brake=None,speed=None,gear=None,target=None,error=None,slips=None,lateral_slips=None):
        if self.historical:return
        row=[float('nan')]*35
        row[3]=speed if speed is not None else float('nan')
        row[6]=target if target is not None else float('nan')
        row[5]=error if error is not None else float('nan')
        row[4]=gear if gear is not None else float('nan')
        row[17:20]=[steer,throttle,brake]
        if slips is not None:row[27:31]=slips
        if lateral_slips is not None:row[31:35]=lateral_slips
        self._display_inputs(self._input_columns[0],row)

    def _read_archive(self,run,clock):
        if clock is None or (clock is not self._benchmark and clock is not self._previous_clock):return
        cursor=clock.cursor
        try:
            clock.read_more(run/'drive.csv')
        except (OSError,ValueError):
            if clock is self._benchmark:self._benchmark=None
            else:self._previous_clock=None
        else:
            if clock.cursor>cursor:
                self.after(5,lambda:self._read_archive(run,clock))
                return
            if (clock.trace and clock.elapsed>0 and not clock.finished
                    and not any(record[0]==clock.lap for record in clock.completed)):
                clock.partial_record=(clock.lap,round(clock.elapsed*1000),{},clock.final_settings,
                                      clock.trace,clock.loads,clock.speeds,clock.line_errors)
                clock.completed.append(clock.partial_record)
                clock.invalid_splits[id(clock.partial_record)]=clock.results.copy()
                clock.record_reasons[id(clock.partial_record)]=tuple(sorted(clock.current_reasons))
            if clock is self._benchmark:self._archive_ready=True
            else:self._previous_ready=True
        self._refresh_lap()

    @staticmethod
    def _lap_status(clock,record):
        reasons=list(clock.record_reasons.get(id(record),()))
        if record is getattr(clock,'partial_record',None):
            if 'Incomplete lap' not in reasons:reasons.append('Incomplete lap')
        elif not reasons and id(record) in clock.invalid_splits:reasons.append('Invalid lap')
        elif not reasons and not record[2]:reasons.append('Unranked')
        return ' · '+', '.join(reasons) if reasons else ''

    def _refresh_lap(self):
        options={}
        archive=self._benchmark if self._archive_ready else None
        previous=self._previous_clock if self._previous_ready else None
        live=self._live_clock or self.manual_clock
        current=live or archive
        last=archive if live else previous
        owners={}
        for title,clock in (('Last session',last),('Current session',current)):
            if clock:
                for index,record in enumerate(clock.completed,1):
                    label=f'{title} · Lap {record[0]} · {lap_time(record[1])}'
                    label+=self._lap_status(clock,record)
                    if label in options:label+=f' (#{index})'
                    options[label]=record
                    owners[id(record)]=clock
        latest=next(reversed(options.values()),None)
        fastest=min((r for r in (current.completed if current else [])
                     if r is not getattr(current,'partial_record',None)
                     and 'Incomplete lap' not in current.record_reasons.get(id(r),())),
                    key=lambda r:r[1],default=None)
        if fastest is None and current and current.completed:
            fastest=current.completed[-1]
        latest_label='Latest lap'
        fastest_label='Fastest lap'
        active=bool(live and live.lap is not None and not live.finished)
        if active:
            latest=(live.lap,round(live.elapsed*1000),live.results,None,live.trace,live.loads,live.speeds,live.line_errors)
            latest_label+=' · live'
            if not live.valid:
                latest_label+=' · '+(', '.join(sorted(live.current_reasons)) or 'Invalid lap')
        elif latest:
            latest_label+=' · '+lap_time(latest[1])
            latest_label+=self._lap_status(owners[id(latest)],latest)
        if fastest:
            fastest_label+=' · '+lap_time(fastest[1])
            fastest_label+=self._lap_status(current,fastest)
        values=(fastest_label,latest_label,*reversed(options))
        if values!=self._lap_picker['values']:self._lap_picker.configure(values=values)
        choice=self._lap_choice.get()
        running=False
        if choice.startswith('Fastest lap'):
            selected=fastest
            self._lap_choice.set(fastest_label)
        elif choice in options:selected=options[choice]
        else:
            selected=latest
            running=active
            self._lap_choice.set(latest_label)
        self._display_lap,ms,splits,self._lap_settings,self._lap_trace,self._lap_loads,self._lap_speeds,self._lap_errors=selected or (None,None,{},None,[],{},{},{})
        self._session_clock=live if running else owners.get(id(selected),current)
        if self._session_clock:
            splits=self._session_clock.invalid_splits.get(id(selected),splits)
        self._completed_ms=None if running else ms
        self._settings_button.configure(state='normal' if self._lap_settings and not running else 'disabled')
        session_best=self._session_clock.best_lap_splits if self._session_clock else {}
        car=(getattr(self._session_clock,'record_cars',{}).get(id(selected),getattr(self._session_clock,'car',None)))
        self._record_car=car
        records=self._record_times(car)
        self._splits={k:(v,rank_split(k,v,self._reference_splits,session_best,first_is_green=True,personal_best=records))
                      for k,(v,_) in splits.items()}
        invalid=bool(running and not live.valid) or bool(
            not running and self._session_clock and selected is not None
            and id(selected) in self._session_clock.invalid_splits
            and selected is not getattr(self._session_clock,'partial_record',None))
        self._lap_time_label.configure(fg='white')
        self._last_lap_time.set('')
        if ms is None:self._lap_time.set('Lap time  —')
        else:
            text=f'Lap {self._display_lap}  ·  {lap_time(ms)}'+('  ·  live' if running else '')
            if invalid:text+='  💥'
            if running:
                previous=next((record for clock in (live,archive) if clock
                               for record in reversed(clock.completed)
                               if record is not getattr(clock,'partial_record',None)),None)
                self._last_lap_time.set('   |   Last lap '+(lap_time(previous[1]) if previous else '—'))
            self._lap_time.set(text)
        self.redraw()

    def _show_lap_settings(self):
        rows=[]
        settings=self._lap_settings or ('',)*len(SLIDER_NAMES)
        sliders=CURRENT_SLIDERS if len(settings)==len(CURRENT_SLIDERS) else DRIVE_SLIDERS if len(settings)==len(DRIVE_SLIDERS) else SLIDER_NAMES
        for (key,title),raw in zip(sliders.items(),settings):
            try:value=(f'{float(raw):+.1f}%' if sliders is CURRENT_SLIDERS else
                       f'{round(float(raw)) if sliders is DRIVE_SLIDERS else slider_percent(key,float(raw))}%')
            except (ValueError,OverflowError):value='Not recorded'
            rows.append(f'{title}    {value}')
        messagebox.showinfo(f'Lap {self._display_lap} · Recorded driving settings','\n'.join(rows),parent=self)

    def _load_events(self,map_file):
        path=Path(map_file)
        if not path.is_file():return
        try:
            stamp=(str(path.resolve()),path.stat().st_mtime_ns)
            if stamp!=getattr(self,'_map_stamp',None):
                obj=json.loads(path.read_text(encoding='utf8'))
                if obj.get('schema')!='APEX5_RIVALS_TRACK_MAP_V1':return
                self._controls_file=checkpoint_controls_path(DATA/'tracks',obj['route_key'])
                self._raw_map=obj
                recover_marker_steps(obj,DATA/'sessions',obj['route_key'])
                self._map_stamp=stamp
            prefs=self._controls_file
            key=(stamp,prefs.stat().st_mtime_ns if prefs.exists() else None)
            if key==self._data_key:return
            controls=self._read_margin_controls(prefs)
            records=self._raw_map['checkpoint_recovery_waypoints']
            legacy=self._raw_map.get('checkpoint_strength')
            if legacy is not None:records=[{'initial_margin':legacy,**r} for r in records]
            attached=margin_checkpoint_ids(self._raw_map,controls)
            self._events={**self._raw_map,'checkpoint_recovery_waypoints':[
                r for r in visible_waypoints(records,controls) if r['id'] in attached]}
            self._events['collisions']=visible_waypoints(self._raw_map.get('collisions',[]),controls)
            if not self.historical:controls=migrate_sector_controls(prefs,controls,self._raw_map,self._timing.gates,self._turns,
                self._stations,self._curvature,self._length,self._closed,
                previous_gates=reference_timing(self._reference_file,self._length,legacy=True)[0]
                    if self._reference_file and self._reference_file.is_file() else None)
            self._set_line(controls)
            self._data_key=key
        except (OSError,ValueError,KeyError):pass

    def _set_line(self,controls):
        controls=remap_sector_layout(None,controls,self._raw_map,self._timing.gates,
                                    getattr(self,'_legacy_sector_gates',self._timing.gates))
        self._margins_locked=bool(controls.get('margins_locked'))
        self._auto_margins_enabled=bool(controls.get('auto_margins_enabled',True))
        self._minis,self._line_anchors=sector_line_settings(self._timing.gates,controls,current_auto_margins(self._raw_map,controls))
        margins=[abs(m['margin_m']) for m in self._minis.values()]
        self._margin_summary=f'Corner margin · Avg {sum(margins)/max(1,len(margins)):.2f} m · Max {max(margins,default=0.):.2f} m'
        self._has_saved_margins=any(k.startswith('mini_') for k in controls) or any(
            m.get('auto_margin') for m in self._minis.values())
        self._update_line_geometry()

    def _read_margin_controls(self,path):
        return read_controls(path,self._saved_margins.get('controls',{}))

    def _sync_margin_controls(self):
        margin_state=(self._margins_locked,self._has_saved_margins,bool(self._line_anchors),self._auto_margins_enabled) if len(self._line) else None
        if margin_state and margin_state!=getattr(self,'_margin_ui_state',None):
            self._margin_ui_state=margin_state
            self._locked.set(self._margins_locked)
            self._lock_button.configure(state='normal')
            self._auto_margins.set(self._auto_margins_enabled)
            self._auto_margin_button.configure(state='disabled' if self.historical or self._margins_locked else 'normal')
            self._smooth_button.configure(state='disabled' if self._margins_locked else 'normal')
            self._margin_link.configure(state='disabled' if self._margins_locked or self.historical else 'normal')
            self._delete_margins.configure(state='normal' if self._has_saved_margins and not self._locked.get() else 'disabled')

    def _toggle_margin_lock(self):
        controls=self._read_margin_controls(self._controls_file)
        controls['margins_locked']=self._locked.get()
        atomic_json(self._controls_file,controls)
        self._set_line(controls)
        self.redraw()

    def _toggle_auto_margins(self):
        if self.historical or not self._controls_file:return
        controls=self._read_margin_controls(self._controls_file)
        if controls.get('margins_locked'):
            self._auto_margins.set(bool(controls.get('auto_margins_enabled',True)))
            return
        controls['auto_margins_enabled']=self._auto_margins.get()
        atomic_json(self._controls_file,controls)
        self._set_line(controls)
        self.redraw()

    def _smooth_reference(self,mode):
        if not len(self._line):
            self._note.set('Load a reference lap to smooth its line')
            return
        path=self._controls_file
        try:
            previous=self._read_margin_controls(path).get('smooth_metres',{}).get(mode,1.)
        except (OSError,ValueError) as exc:
            messagebox.showerror('Smooth racing line',str(exc),parent=self)
            return
        dialog=tk.Toplevel(self)
        dialog.title('Smooth racing line')
        dialog.transient(self.winfo_toplevel())
        ttk.Label(dialog,text=f'Maximum inward offset (0–{MAX_CHECKPOINT_MARGIN_M:g} m)').pack(padx=16,pady=5)
        entry=ttk.Entry(dialog)
        entry.insert(0,str(previous))
        entry.pack(padx=16,pady=6)
        def apply():
            try:metres=number(entry.get(),0.,MAX_CHECKPOINT_MARGIN_M)
            except ValueError as exc:
                messagebox.showerror('Smooth racing line',str(exc),parent=dialog)
                return
            dialog.destroy()
            if path==self._controls_file:self._apply_smoothing(mode,metres)
        ttk.Button(dialog,text='Apply',command=apply).pack(pady=(0,12))
        dialog.grab_set()

    def _apply_smoothing(self,mode,metres):
        action=(f'Apex will then apply {mode} smoothing up to {metres:g} m.' if metres
                else 'At 0 m, only active avoidance corrections will shape the line.')
        if not messagebox.askyesno('Smooth racing line',
                'Are you sure? This resets all manual center and boundary margins and replaces previous smoothing. '
                f'Collision and checkpoint-miss corrections keep their current settings.\n\n{action}',
                default=messagebox.NO,parent=self):return
        try:
            path=self._controls_file
            track_map=path.parent.parent/(path.stem+'.json')
            controls=self._read_margin_controls(path)
            if controls.get('margins_locked'):return
            evidence=[self._raw_map]
            if track_map.is_file():
                evidence.append(json.loads(track_map.read_text(encoding='utf8')))
            protected=set()
            for track in evidence:
                for key,auto in current_auto_margins(track,controls).items():
                    protected.add(key)
                    for point in auto.get('points',[auto]):
                        protected.update(point.get('affected_minis',()))
            updated=smooth_sector_margins(self._stations,self._curvature,self._timing.gates,
                self._closed,controls,mode,metres,protected)
            updated['smooth_metres']={**controls.get('smooth_metres',{}),mode:metres}
            if updated!=controls:
                updated['sector_line_version']=2
                atomic_json(self._controls_file,updated)
            self._set_line(updated)
            self._show_reference.set(True)
            self.redraw()
            count=sum(key.startswith('mini_') and key not in protected and value.get('smooth_mode')==mode
                      for key,value in updated.items())
            self._note.set(f'Smooth {mode} · {count} mini-sector margins')
        except (OSError,ValueError) as exc:
            messagebox.showerror('Smooth racing line',str(exc),parent=self)

    def _clear_margins(self):
        path=self._controls_file
        if not messagebox.askyesno('Delete all racing line adjustments',
                'Are you sure? This will permanently delete all racing line adjustments for this reference lap, '
                'including manual margins, smoothing offsets, and auto margins. '
                'With auto racing line adjustment enabled, future checkpoint misses and collisions can adjust the line again in 1 m steps, up to 3 m either way.',
                parent=self,default=messagebox.NO):return
        try:
            controls=self._read_margin_controls(path)
            if controls.get('margins_locked'):return
            controls.pop('cleared_auto_margins',None)
            controls.pop('restored_auto_margins',None)
            controls.pop('reverted_collisions',None)
            controls.pop('reverted_checkpoints',None)
            controls['auto_margin_generation']=controls.get('auto_margin_generation',0)+1
            for key in list(controls):
                if key.startswith(('mini_','curve_','turn_')):
                    del controls[key]
                elif key.startswith(('checkpoint_recovery_','collision_')):
                    for field in ('margin','margin_m','direction'):
                        controls[key].pop(field,None)
            controls['sector_line_version']=2
            atomic_json(path,controls)
        except (OSError,ValueError) as exc:
            messagebox.showerror('Delete all racing line adjustments',str(exc),parent=self)
            return
        if self._controls_file==path:
            self._data_key=None
            self._set_line(controls)
            self.redraw()

    def _legend_menu(self,event,collision):
        kind='collisions' if collision else 'checkpoints'
        field='collisions' if collision else 'checkpoint_recovery_waypoints'
        path=getattr(self,'_controls_file',None)
        if path is None:return 'break'
        controls=self._read_margin_controls(path)
        records=visible_waypoints(getattr(self,'_raw_map',{}).get(field,[]),controls)
        ids=list(dict.fromkeys(record['id'] for record in records))
        def delete_all():
            if messagebox.askyesno('Delete track markers',
                    f'Permanently delete all {len(ids)} {kind} from this track map?',
                    parent=self):
                self._change_checkpoint(path,ids,'delete')
        menu=tk.Menu(self,tearoff=False)
        menu.add_command(label=f'Delete all {kind} ({len(ids)})…',
                         command=delete_all,state='normal' if ids else 'disabled')
        try:menu.tk_popup(event.x_root,event.y_root)
        finally:menu.grab_release()
        return 'break'

    def _change_checkpoint(self,path,waypoint_id,action,value=None):
        try:
            controls=self._read_margin_controls(path)
            if action in ('margin','revert','restore') and controls.get('margins_locked'):return
            if action=='delete':
                ids=waypoint_id if isinstance(waypoint_id,list) else [waypoint_id]
                for identifier in ids:controls[identifier]={'deleted':True}
            elif action in ('revert','restore'):
                field=f'reverted_{value}s'
                reverted=set(controls.get(field,()))
                if action=='revert':reverted.add(waypoint_id)
                else:reverted.discard(waypoint_id)
                controls[field]=sorted(reverted)
            else:
                record=controls.setdefault(waypoint_id,{})
                record.update(value)
                if 'exit_join_m' not in value:record.pop('smooth_mode',None)
            atomic_json(path,controls)
        except (OSError,ValueError) as exc:
            messagebox.showerror('Track marker settings',str(exc),parent=self)
            return
        if self._controls_file==path:
            self._data_key=None
            if self._map_stamp:self._load_events(self._map_stamp[0])
            else:
                self._set_line(controls)
                self._events['collisions']=visible_waypoints(self._raw_map.get('collisions',[]),controls)
                attached=margin_checkpoint_ids(self._raw_map,controls)
                self._events['checkpoint_recovery_waypoints']=[
                    record for record in visible_waypoints(
                        self._raw_map.get('checkpoint_recovery_waypoints',[]),controls)
                    if record['id'] in attached]
            self.redraw()

    def _checkpoint_menu(self,event,record):
        if self.historical:return
        collision=record.get('kind')=='collision'
        title='Collision' if collision else 'Checkpoint'
        path=self._controls_file
        wid=record['id']
        menu=tk.Menu(self,tearoff=False)
        kind=title.lower()
        controls=self._read_margin_controls(path)
        reverted=wid in controls.get(f'reverted_{kind}s',())
        entries=[]
        for auto in current_auto_margins(self._raw_map,controls).values():
            for point in auto.get('points',[auto]):
                changes=point.get(kind+'_steps',{}).get(wid,[])
                if changes:entries.append((point,changes))
        count=sum(len(changes) for _,changes in entries)
        observations='Hits' if collision else 'Checkpoint misses'
        menu.add_command(label=f"{observations}: {record.get('observation_count',0)}   ·   Adjustments in current margins: {count}",state='disabled')
        for point,changes in entries:
            total=sum(changes)
            where=f"Boundary {point['boundary']}" if 'boundary' in point else f"Mini {point['mini']}"
            side='left' if total>0 else 'right' if total<0 else 'centered'
            menu.add_command(label=f"{where} at {point['s_m']:.0f} m · {abs(total):.2f} m {side}"+(' (reverted)' if reverted else ''),state='disabled')
            history=tk.Menu(menu,tearoff=False)
            for i,delta in enumerate(changes,1):
                history.add_command(label=f"{i}.  {abs(delta):.2f} m {'left' if delta>0 else 'right'}",state='disabled')
            menu.add_cascade(label=f'{where} adjustment history',menu=history)
            if point.get('partial_history'):
                menu.add_command(label='Earlier adjustments unavailable in saved logs',state='disabled')
        action='restore' if reverted else 'revert'
        menu.add_command(label=f'{action.capitalize()} {kind} margins',
                         state='normal' if (count or reverted) and not controls.get('margins_locked') else 'disabled',
                         command=lambda:self._change_checkpoint(path,wid,action,kind))
        menu.add_separator()
        menu.add_command(label=f'Delete {title.lower()}',command=lambda:self._change_checkpoint(path,wid,'delete'))
        try:menu.tk_popup(event.x_root,event.y_root)
        finally:menu.grab_release()

    def update(self,reference_csv=None,map_file=None,live=None):
        if reference_csv:
            previous=self._route_key
            try:self._load_geometry(reference_csv)
            except (OSError,ValueError):pass
            if self._route_key!=previous:
                self._lap_choice.set('Latest lap' if self._live_clock else 'Fastest lap')
                if self._archive_run:
                    self.after(1,lambda run=self._archive_run,clock=self._benchmark:self._read_archive(run,clock))
                if self._previous_run:
                    self.after(1,lambda run=self._previous_run,clock=self._previous_clock:self._read_archive(run,clock))
        if live and 'sector_grip' in live:self._sector_grip_live=live['sector_grip']
        self._lap_speed_trial_live=live.get('speed_trials') if live else None
        self._mini_speed_learning=live.get('mini_sector_speed_learning') if live else None
        if map_file:self._load_events(map_file)
        if getattr(self,'_timing_run',None):
            try:
                self._timing.read_more(self._timing_run/'drive.csv')
            except (OSError,ValueError):
                pass
        if live and all(k in live for k in ('x','z')):
            try:self._car=(float(live['x']),float(live['z']),float(live.get('heading_rad',0.)))
            except (TypeError,ValueError):pass
        self._refresh_lap()

    def _update_line_geometry(self):
        offsets=checkpoint_offsets(self._stations,self._length,self._closed,self._line_anchors,self._curvature)
        self._offsets=offsets
        manual=[a for a in self._line_anchors if a.get('kind')!='checkpoint_auto']
        self._manual_offsets=(offsets if len(manual)==len(self._line_anchors) else
            checkpoint_offsets(self._stations,self._length,self._closed,manual,self._curvature))
        self._line=self._source+self._normals*offsets[:,None]
        self._segments=np.diff(self._line,axis=0)
        self._segment_sq=np.maximum(np.sum(self._segments**2,axis=1),1e-12)

    def time_manual_frame(self,frame):
        route=self._manual_route
        if route is None:return
        from .v5_sector_records import SectorRecords,car_key
        car=(frame.car_ordinal,frame.car_pi,frame.drivetrain)
        key=car_key(car)
        if not key:return
        book=getattr(self,'_manual_record_book',None)
        if book is None or book.key!=key or getattr(self,'_manual_record_track',None)!=self._manual_reference_key:
            if book:book.flush(force=True)
            self._manual_record_book=SectorRecords(car,self._manual_reference_key,self._timing.gates,'manual')
            self._manual_record_track=self._manual_reference_key
        if self.manual_clock is None:
            def record(lap,car,splits):
                self._manual_record_book.record_lap(lap,car,splits)
            self.manual_clock=ManualSectorTiming(self._timing.gates,on_valid_lap=record)
            self._lap_choice.set('Latest lap')
        clock=self.manual_clock
        fix=route.locate(frame.pos_x,frame.pos_y,frame.pos_z,getattr(clock,'station',None))
        offset=fix.lateral_m-np.interp(fix.s,self._stations,self._offsets)
        from collections import deque
        from .v5_track_awareness import collision_impulse
        history=getattr(self,'_manual_collision_history',None)
        if history is None or getattr(self,'_manual_collision_car',None)!=key:
            history=self._manual_collision_history=deque(maxlen=32)
            self._manual_collision_car=key
        now=frame.timestamp_ms/1000.
        if history and not 0<=now-history[-1][0]<=.5:history.clear()
        collision=collision_impulse(frame,history,now) is not None
        history.append((now,frame,None))
        clock.observe(frame,fix.s,offset,fix.distance_m<=25.,collision=collision)

    def _record_times(self,car=None):
        from .v5_sector_records import read_records,car_key
        import time
        car=car or getattr(self,'_record_car',None)
        key=car_key(car)
        track=getattr(self,'_manual_reference_key',None)
        gates=getattr(getattr(self,'_timing',None),'gates',())
        cache=getattr(self,'_record_cache',None)
        identity=(key,track,tuple(gates))
        now=time.monotonic()
        if cache and cache[0]==identity and now-cache[1]<1.:return cache[2]
        result=read_records(key,track,gates) if key and track and gates else {}
        self._record_cache=(identity,now,result)
        return result

    def _station_at(self,event):
        if not hasattr(self,'_transform'):return None
        cx,cz,scale,w,h=self._transform
        point=(cx+(event.x-w*.5)/scale,cz-(event.y-h*.5)/scale)
        offsets=point-self._line[:-1]
        fractions=np.clip(np.einsum('ij,ij->i',offsets,self._segments)/self._segment_sq,0,1)
        distances=np.linalg.norm(offsets-self._segments*fractions[:,None],axis=1)
        idx=int(np.argmin(distances))
        if distances[idx]*scale<=12:
            return self._stations[idx]+fractions[idx]*(self._stations[idx+1]-self._stations[idx])

    def _mini_at_station(self,station):
        return min(len(self._timing.gates)-1,max(1,int(np.searchsorted(self._timing.gates,station,side='right'))))

    def _zoom_from_map(self,event):
        for tag in self.canvas.gettags('current'):
            if tag.startswith('join_'):
                self._edit_mini(self._zoomed_mini,int(tag[5:]))
                return 'break'
        station=self._station_at(event)
        if station is not None:self._zoom_mini(self._mini_at_station(station))

    def _zoom_mini(self,mini):
        if mini is None or not len(self._line):return
        self._margin_drag=None
        self._zoomed_mini=mini
        if self.historical and self._replay_frames:self._set_replay_range()
        self._restart_flash()
        self.redraw()

    def _highlighted_mini(self):
        return self._zoomed_mini or self._mini_hover or self._map_hover

    def _draw_track_highlight(self):
        mini=self._highlighted_mini()
        if mini:
            cx,cz,scale,w,h=self._transform
            xs,zs=self._mini_points(mini).T
            coords=np.column_stack(((xs-cx)*scale+w*.5,h*.5-(zs-cz)*scale))
            self.canvas.coords('mini_highlight',*coords.ravel())
        self.canvas.itemconfigure('mini_highlight',state='normal' if mini and self._flash_visible else 'hidden')

    def _restart_flash(self):
        if self._flash_timer is not None:self.after_cancel(self._flash_timer)
        self._flash_visible=True
        self._flash_timer=self.after(650,self._flash_mini) if self._highlighted_mini() else None

    def _flash_mini(self):
        self._flash_timer=None
        if not self._highlighted_mini():return
        self._flash_visible=not self._flash_visible
        self.canvas.itemconfigure('mini_highlight',state='normal' if self._flash_visible else 'hidden')
        self._timing_bar.itemconfigure('bar_highlight',state='normal' if self._flash_visible else 'hidden')
        self._flash_timer=self.after(650,self._flash_mini)

    def destroy(self):
        if self.historical:
            self._stop_replay()
            for key,binding in self._step_bindings.items():
                self.winfo_toplevel().unbind(key,binding)
        if self._flash_timer is not None:self.after_cancel(self._flash_timer)
        super().destroy()

    def _grip_offset_text(self,mini):
        if mini is None:return ''
        learning=getattr(self,'_mini_speed_learning',None)
        matched=(not learning or not learning.get('reference_file') or str(Path(learning['reference_file']).resolve())==str(getattr(self,'_reference_file','')))
        if (not self.historical and learning and matched and self._live_clock
                and self._lap_choice.get()=='Latest lap' and 1<=mini<=len(learning['percents'])):
            current=learning['percents'][mini-1];best=learning['best_percents'][mini-1]
            ms=learning['best_ms'][mini-1]
            state=learning['states'][mini-1]
            status='paused' if not learning['enabled'] else state.get('phase','settled' if state.get('settled') else 'trial' if ms is not None else 'baseline')
            best_label=f'{best:+.1f}%' if best is not None else 'untested'
            if learning.get('scoring')=='timing_first':
                delta=state.get('last_delta_ms')
                detail=f" · local {delta/1000.:+.3f} s" if delta is not None else ''
                if state.get('collision_cap') is not None and learning['enabled']:
                    status=f"collision recovery {state.get('collision_clean_passes',0)}/3 clean"
                    detail=f" · max {state['collision_cap']/10.:+.1f}%"
                return (f"Speed slider {current:+.1f}% ({100.+current:.1f}%) · fastest lap {best_label}\n"
                        f"Base {learning['base_percent']:+.1f}% · {status}{detail}")
            if learning.get('schema',0)>=6:
                status=status.replace('baseline','measuring').replace('awaiting evidence','awaiting full pass')
                retry=state.get('cooldown',0)
                if retry and learning['enabled']:status+=f' · retry after {retry} clean pass'
                peak=state.get('last_error_m')
                detail=f" · last max {peak:.2f} m" if peak is not None else ''
                return (f"Speed slider {current:+.1f}% ({100.+current:.1f}%) · within limit {best_label}\n"
                        f"Base {learning['base_percent']:+.1f}% · {status}{detail}")
            return (f"Speed slider {current:+.1f}% ({100.+current:.1f}%) · best {best_label}\nBase {learning['base_percent']:+.1f}% · {status}"
                    +(f" · accepted {ms/1000.:.3f} s" if ms is not None else ''))
        clock=(getattr(self,'_selected_lap_clock',None) or self._session_clock) if self.historical else self._session_clock
        recorded=getattr(clock,'speed_adjustments',{}).get(self._display_lap,{}).get(mini)
        if recorded:
            current=recorded['current'];best=recorded['best'];effective=recorded['effective'];base=recorded.get('base')
            return (f"Recorded speed slider {current:+.1f}% ({100.+current:.1f}%)"
                    +(f"\nBase {base:+.1f}% · " if base is not None else '\n')
                    +(f"Best tested {best:+.1f}%" if best is not None else '')
                    +(f" · blended {effective:+.1f}%" if effective is not None else ''))
        trial=getattr(self,'_lap_speed_trial_live',None)
        if not self.historical and trial and trial.get('enabled'):
            if trial.get('mode')=='connected_sequences':
                values=trial['offsets_kmh']
                state=next((s for g,s in zip(trial['groups'],trial['states']) if mini in g),{})
                label='sequence held' if state.get('locked') else 'sequence trial' if state.get('trial') is not None else 'sequence baseline'
                if 'phase_targets' in trial:
                    phases=trial['phase_targets'][mini-1]
                    detail=' · '.join(f'{p.title()} {v:.1f} km/h' for p,v in phases.items())
                    cut=trial['collision_cuts'][mini-1]
                    if cut:detail+=f' · Collision {cut:+.1f} km/h'
                    return ' · '.join(filter(None,(label,detail)))
                return f"Speed-plan offset {values[mini-1]:+.2f} km/h · {label}"
            return f"Speed-plan increase +{trial['offset_kmh']:.2f} km/h"
        return ''

    def _inspect_station(self,event):
        self._pointer=event
        station=self._station_at(event) if event is not None else None
        mini=self._mini_at_station(station) if station is not None else None
        if mini!=self._map_hover:
            self._map_hover=mini
            if not self._zoomed_mini:
                self._restart_flash()
                self._draw_track_highlight()
                self._draw_bar_highlight()
        selected=self._highlighted_mini()
        self._draw_hover_number(selected)
        replay=self._replay_readout if self.historical else None
        if replay:selected,station,_=replay
        self._grip_info.set(self._grip_offset_text(selected))
        parts=[]
        if selected:
            start,end=self._timing.gates[selected-1:selected+1]
            parts.extend((f'S{sector_number(selected,len(self._timing.gates)-1)} · Mini {selected}',
                          f'{start:,.0f}–{end:,.0f} m'))
        elif len(self._line):
            parts.extend((f'Whole lap  |  {self._length:,.0f} m',self._margin_summary))
        surface_text=''
        if self._surface is not None and selected:
            sample=station if station is not None and start<=station<=end else (start+end)*.5
            bend=float(np.interp(sample,self._stations,self._curvature))
            surface_text=f'{sample:,.0f} m  ·  '+self._surface.describe(sample,bend)
        self._surface_info.set(surface_text)
        if station is not None and (not selected or mini==selected):
            parts.append(f'{station:,.0f} m')
            for number,(entry,_,exit_station) in enumerate(self._turns,1):
                inside=entry<=station<=exit_station if entry<=exit_station else station>=entry or station<=exit_station
                if inside:
                    parts.append(f'T{number}')
                    break
        self._mini_heading.set('  |  '.join(parts))
        rows=[]
        timing=[]
        self._sync_margin_controls()
        if selected:
            margin=self._minis[selected]
            auto=margin.get('auto_margin')
            status='Auto margin unused'
            if auto:
                status=(f'Auto margin used · {auto["margin_m"]:.2f} m {auto["direction"]}'
                        if auto['margin_m'] else 'Auto margin used · 0.00 m (centered)')
                status+=' · '+' + '.join(auto.get('sources',['checkpoint']))
                if 'boundary' in auto:
                    owner=auto['boundary']
                    status+=f' · boundary {owner}/{owner%len(self._minis)+1}'
                if len(auto.get('points',()))>1:
                    status+=f' at {auto["s_m"]:.0f} m (latest of {len(auto["points"])} locations)'
                if not margin['auto_active']:status+=' (cleared)'
            margin_text=f'Margin {margin["margin_m"]:.2f} m {margin["direction"]}'
            self._mini_heading.set('  |  '.join([*parts,margin_text,status]))
        if replay:
            self._show_replay_info(*replay)
            return
        if selected or self._display_lap is not None:
            ms=self._splits.get(selected,(None,None))[0] if selected else self._completed_ms
            last=self._session_clock.best_lap_splits if self._session_clock else {}
            comparisons=(('reference',self._reference_splits,'reference pace'),) if self.historical else (
                ('session',last,'ahead of best lap'),('reference',self._reference_splits,'reference pace'))
            for comparison,targets,positive in comparisons:
                target=targets.get(selected)
                if selected is None:
                    target=self._whole_target(comparison)
                gain=target-ms if ms is not None and target is not None else None
                timing.append((self._mini_delta(selected,comparison),comparison_color(gain,positive)))
            record_ms=self._record_times().get(selected) if selected else None
            if record_ms is not None:
                delta=f' · Δ {(ms-record_ms)/1000.:+.3f} s' if ms is not None else ''
                timing.append((f'Car all-time best {lap_time(record_ms)}'+delta,
                               COLORS['all-time best'] if ms is not None and ms<=record_ms else MUTED))
            clock=self._session_clock
            best_label=f'Best L{clock.best_lap_number}' if clock and clock.best_lap_number is not None else 'Best lap'
            if self.historical:best_label='Reference'
            heading=f'{"Metric":<15}{"Lap":>9}{"Δ Ref":>14}'
            if not self.historical:heading+=f'{("Δ "+best_label):>13}'
            rows.append(((heading,None),))
            best=clock.best_loads if clock else {}
            load_rows=zip(('Avg accel (g)','Avg decel (g)','Avg lateral (g)'),load_means(self._lap_loads,selected),
                          load_means(self._reference_loads,selected),load_means(best,selected))
            speed_rows=zip(('Entry (km/h)','Minimum (km/h)','Exit (km/h)'),speed_summary(self._lap_speeds,selected),
                           speed_summary(self._reference_speeds,selected),speed_summary(clock.best_speeds if clock else {},selected))
            peak_rows=zip(('Max accel (g)','Max decel (g)','Max speed (km/h)','Max lateral (g)'),
                          peak_summary(self._lap_loads,self._lap_speeds,selected),
                          peak_summary(self._reference_loads,self._reference_speeds,selected),
                          peak_summary(best,clock.best_speeds if clock else {},selected))
            error_rows=zip(('Avg error (m)','Max error (m)'),line_distances(self._lap_errors,selected),
                           (None,None),line_distances(clock.best_line_errors if clock else {},selected))
            loads=list(load_rows)
            peaks=list(peak_rows)
            for name,val,ref,fast in (loads[0],peaks[0],loads[1],peaks[1],loads[2],peaks[3],
                                      *speed_rows,peaks[2],*error_rows):
                digits=1 if 'km/h' in name else 2
                actual='—' if val is None else f'{val:.{digits}f}'
                dr='—' if ref is None or val is None else f'{val-ref:+.{digits}f}'
                db='—' if fast is None or val is None else f'{val-fast:+.{digits}f}'
                ref_gain=None if ref is None or val is None else round(val-ref,digits)
                best_gain=None if fast is None or val is None else round(val-fast,digits)
                ref_color=comparison_color(ref_gain,'reference pace')
                if name.endswith('(m)'):
                    dr,actual=actual,''
                    ref_color=error_color(val)
                    if best_gain is not None:best_gain=-best_gain
                    if name=='Max error (m)' and val is not None:
                        dr+=' '+line_stats(self._lap_errors,selected).side
                cells=((f'{name:<15}{actual:>9}',None),(f'{dr:>14}',ref_color))
                if not self.historical:
                    cells+=((f'{db:>13}',comparison_color(best_gain,'ahead of best lap')),)
                rows.append(cells)
        self._set_info(timing,rows)

    def _show_replay_info(self,mini,station,clip_time):
        lo,hi=self._timing.gates[mini-1:mini+1]
        station=float(np.clip(station,lo,hi))
        # Compare the selected lap and reference at the same track station.
        samples=[];times=[]
        for frames in (self._replay_frames[0],self._reference_frames):
            progress=frames[:,7]
            if progress[-1]<lo or progress[0]>hi:
                samples.append(np.full(15,np.nan));times.append(None);continue
            t=float(np.interp(station,progress,frames[:,0])) if samples else clip_time
            times.append(max(0.,t-np.interp(lo,progress,frames[:,0])))
            idx=max(0,int(np.searchsorted(frames[:,0],t,side='right'))-1)
            # At the exit gate use the last sample belonging to this sector.
            if frames[idx,8]>mini:idx=max(0,int(np.searchsorted(progress,hi))-1)
            values=np.r_[frames[idx,9:17],frames[idx,20:27]] if frames[idx,8]==mini else np.full(15,np.nan)
            # Match the other replay measurements: show this frame's error,
            # while the non-replay lap summary retains its average error.
            if frames[idx,8]==mini:values[6]=frames[idx,5]
            # The final recorded frame in the selected mini holds its full
            # accumulated peaks, independent of the current replay position.
            last=int(np.searchsorted(frames[:,8],mini,side='right'))-1
            if last>=0 and frames[last,8]==mini:
                values[8:12]=frames[last,20:24]
            # Measure speed strictly within this sector's distance bounds,
            # including interpolated speeds where a frame straddles a gate.
            first=int(np.searchsorted(progress,lo,side='left'))
            end=int(np.searchsorted(progress,hi,side='right'))
            boundary_speeds=np.interp((max(lo,progress[0]),min(hi,progress[-1])),progress,frames[:,3])
            sector_speeds=np.r_[frames[first:end,3],boundary_speeds]
            finite_speeds=sector_speeds[np.isfinite(sector_speeds)]
            values[10]=float(finite_speeds.max()) if finite_speeds.size else np.nan
            samples.append(values)
        timing=[]
        for label,target,color in zip(('Reference lap',),times[1:],('reference pace',)):
            delta=times[0]-target if None not in (times[0],target) else None
            timing.append((f'{label} · {delta:+.3f} s' if delta is not None else f'{label} · —',
                           comparison_color(-delta if delta is not None else None,color)))
        rows=[((f'{"Metric":<15}{"Lap":>9}{"Δ Ref":>14}',None),)]
        metrics=list(zip(
                ('Avg accel (g)','Avg decel (g)','Avg lateral (g)','Entry (km/h)','Minimum (km/h)',
                 'Current (km/h)','Current error (m)','Max error (m)',
                 'Max accel (g)','Max decel (g)','Max speed (km/h)','Max lateral (g)',
                 'Current accel (g)','Current decel (g)','Current lat (g)'),zip(*samples)))
        for i in (12,8,13,9,14,11,3,4,5,10,6,7):
            label,(value,ref)=metrics[i]
            digits=1 if 3<=i<=5 or i==10 else 2
            side=(' L' if value>0 else ' R' if value<0 else '') if i in (6,7) else ''
            if i in (6,7):value,ref=abs(value),abs(ref)
            def cell(v,signed=False):
                return format(v,f'+.{digits}f' if signed else f'.{digits}f') if np.isfinite(v) else '—'
            actual=cell(value)+side
            deltas=(value-ref,)
            cells=[(f'{label:<15}{actual:>9}',error_color(value) if i in (6,7) and np.isfinite(value) else None)]
            for d,width,color in zip(deltas,(14,13),('reference pace','ahead of best lap')):
                gain=(-d if i in (6,7) else d) if np.isfinite(d) else None
                cells.append((cell(d,True).rjust(width),comparison_color(gain,color)))
            rows.append(tuple(cells))
        self._set_info(timing,rows)

    def _set_info(self,timing,rows):
        for label,(text,color) in zip(self._timing_labels,list(timing)+[('',MUTED)]*len(self._timing_labels)):
            label.configure(text=text,fg=color)
        if rows!=self._table_rows:
            self._table_rows=rows
            self._performance.configure(state='normal')
            self._performance.delete('1.0','end')
            for i,row in enumerate(rows):
                if i:self._performance.insert('end','\n',())
                for text,color in row:self._performance.insert('end',text,(color,) if color else ())
            self._performance.configure(state='disabled')

    def _draw_turns(self,xy,w,h):
        c=self.canvas
        occupied=[c.bbox(item) for tag in ('checkpoint','sector_label') for item in c.find_withtag(tag)]
        for number,(_,station,_) in enumerate(self._turns,1):
            i=min(np.searchsorted(self._stations,station),len(self._stations)-1)
            x,y=xy(*self._line[i])
            if not (4<x<w-4 and 24<y<h-22):continue
            nx,nz=self._normals[i]
            color='#f4f7ff'
            c.create_line(x-3*nx,y+3*nz,x+3*nx,y-3*nz,fill=color,width=2)
            for dx,dy in [(nx*15,-nz*15),(-nx*16,nz*16),(20,0),(-20,0),(0,25),(0,-25),(30,16),(-30,-16)]:
                item=c.create_text(x+dx,y+dy,text=f'T{number}',fill=color,font=('Segoe UI',9,'bold'))
                l,t,r,b=c.bbox(item)
                if (l>0 and r<w and t>23 and b<h-21 and
                    all(r+2<a or l>d+2 or b+1<top or t>bot+1 for a,top,d,bot in occupied)):
                    occupied.append((l,t,r,b))
                    break
                c.delete(item)

    def _whole_target(self,comparison):
        if comparison=='reference':return self._reference_ms
        if self._session_clock and self._session_clock.best_lap_number is not None:
            return self._session_clock.best_lap_ms

    def _mini_delta(self,mini,comparison=None):
        split=self._splits.get(mini)
        if comparison is None:
            comparison='reference' if self.historical else 'session'
        if comparison=='reference':
            label='Reference lap'
            target=self._reference_splits.get(mini)
        else:
            benchmark=self._session_clock
            label='Reference lap' if self.historical else 'Session best'
            target=benchmark.best_lap_splits.get(mini) if benchmark else None
        if mini is None:
            ms=self._completed_ms
            target=self._whole_target(comparison)
        else:
            ms=split[0] if split else None
        if comparison=='session' and target is not None:label+=f' (lap {benchmark.best_lap_number})'
        if ms is None or target is None:return f'{label} · {"Lap time" if mini is None else "Split"} unavailable'
        delta=ms-target
        if delta==0:return f'{label} · 0.000 s · even'
        direction='faster' if delta<0 else 'slower'
        return f'{label} · {delta/1000:+.3f} s · {direction}'

    def _bar_mini(self,event):
        if event is not None and 16<=event.y<=45:
            count=len(self._timing.gates)-1
            return min(count,max(1,1+event.x*count//max(210,self._timing_bar.winfo_width())))

    def _inspect_mini(self,event):
        mini=self._bar_mini(event)
        if mini!=self._mini_hover:
            self._mini_hover=mini
            if not self._zoomed_mini:self._restart_flash()
            self.redraw()

    def _mini_points(self,mini):
        gates=self._timing.gates[mini-1:mini+1]
        lo,hi=np.searchsorted(self._stations,gates)
        edges=np.column_stack([np.interp(gates,self._stations,axis) for axis in self._line.T])
        return np.vstack((edges[0],self._line[lo:hi],edges[1]))

    def _draw_hover_number(self,mini):
        canvas=self.canvas
        canvas.delete('hover_number')
        show_margin=self._zoomed_mini and self._show_reference.get() and not self.historical
        if not show_margin or not mini:self._margin_link.place_forget()
        if self.historical or not mini or not len(self._line):return
        start,end=self._timing.gates[mini-1:mini+1]
        station=(start+end)*.5
        px,pz=(np.interp(station,self._stations,axis) for axis in self._line.T)
        cx,cz,scale,w,h=self._transform
        x,y=(px-cx)*scale+w*.5,(cz-pz)*scale+h*.5
        if not (0<=x<=w and 0<=y<=h):
            self._margin_link.place_forget()
            return
        label=canvas.create_text(x+10,y-5,text=str(mini),anchor='sw',
                                 fill='white',font=('Segoe UI',9,'bold'),tags='hover_number',state='disabled')
        l,t,r,b=canvas.bbox(label)
        dx=min(0,canvas.winfo_width()-4-r)
        dy=max(0,3-t)
        canvas.move(label,dx,dy)
        box=canvas.create_rectangle(l+dx-3,t+dy-2,r+dx+3,b+dy+2,fill=BG,outline=PATH,
                                    tags='hover_number',state='disabled')
        canvas.tag_lower(box,label)
        if show_margin:
            _,signed,bend=self._margin_values(mini)
            side=('inside' if signed*bend>=0 else 'outside') if bend else ('left' if signed>=0 else 'right')
            self._margin_link.configure(text=f'Margin {abs(signed):.2f} m {side}')
            width=self._margin_link.winfo_reqwidth()
            height=self._margin_link.winfo_reqheight()
            left=r+dx+6
            if left+width>w:left=l+dx-width-6
            self._margin_link.place(x=max(0,min(left,w-width)),y=max(0,min(t+dy-2,h-height)))

    def _draw_bar_highlight(self):
        bar=self._timing_bar
        bar.delete('bar_highlight')
        mini=self._highlighted_mini()
        if mini:
            width=max(210,bar.winfo_width())/(len(self._timing.gates)-1)
            bar.create_rectangle((mini-1)*width+1,18,mini*width-1,44,
                                 outline='white',width=2,tags='bar_highlight',
                                 state='normal' if self._flash_visible else 'hidden')

    def _draw_margin_arrow(self,mini,xy):
        start,end=self._timing.gates[mini-1:mini+1]
        lo,hi=np.searchsorted(self._stations,(start,end))
        if hi<=lo:return
        i=lo+int(np.argmax(np.abs(self._offsets[lo:hi])))
        offset=self._offsets[i]
        if abs(offset)<.005:return
        x,y=xy(*self._line[i])
        # Use screen-space indicators so small margins remain visible at circuit scale.
        size=.5 if not self._zoomed_mini and self.mode=='fit' else 1.
        length=size*math.copysign(12.+12.*abs(offset),offset)
        nx,nz=self._normals[i]
        self.canvas.create_line(x,y,x+nx*length,y-nz*length,fill=PATH,width=3*size,
                                arrow='last',arrowshape=(8*size,10*size,5*size),
                                tags='margin_arrow',state='disabled')

    def _draw_sectors(self,w,h):
        gates=self._timing.gates
        count=len(gates)-1
        starts=[0,*sector_ends(count)[:-1]]
        bar=self._timing_bar
        width=max(210,bar.winfo_width())
        overlay=self._show_sector_lines.get()
        dash=()
        cx,cz,scale,_,_=self._transform
        gate_points=np.column_stack([np.interp(gates[:-1],self._stations,axis) for axis in self._line.T])
        gate_normals=self._normals[np.minimum(np.searchsorted(self._stations,gates[:-1]),len(self._normals)-1)]
        for i in range(count):
            ms,status=self._splits.get(i+1,(None,'pending'))
            color=COLORS[status]
            x0=i*width/count
            bar.create_rectangle(x0+1,20,(i+1)*width/count-1,26,fill=color,outline='')
            bar.create_text(x0+width/(2*count),35,text=str(i+1),fill='white',
                            font=('Segoe UI',9,'bold'),tags='mini_number')
            if overlay:
                points=self._mini_points(i+1)
                coords=np.column_stack(((points[:,0]-cx)*scale+w*.5,h*.5-(points[:,1]-cz)*scale))
                self.canvas.create_line(*coords.ravel(),fill=color,width=2,dash=dash,tags='racing_line')
            gx,gz=gate_points[i]
            x,y=(gx-cx)*scale+w*.5,h*.5-(gz-cz)*scale
            nx,nz=gate_normals[i]
            if i not in starts:
                self.canvas.create_line(x-3*nx,y+3*nz,x+3*nx,y-3*nz,fill=MUTED,width=1,tags='sector_gate')
                continue
            title=f'S{starts.index(i)+1}'
            value,status=self._splits.get(title,(None,'pending'))
            bar.create_text(x0+5,9,text=f'{title}   {value/1000:.3f} s' if value is not None else f'{title}   —',
                            fill=COLORS[status] if value is not None else MUTED,anchor='w')
            self.canvas.create_line(x-8*nx,y+8*nz,x+8*nx,y-8*nz,fill='white',width=2,tags='sector_gate')
            if 12<x<w-12 and 18<y<h-18:
                self.canvas.create_text(x+12*nx,y-12*nz,text=title,fill='white',tags='sector_label',font=('Segoe UI',9,'bold'))
        caption=f'Lap {self._display_lap}' if self._display_lap is not None else 'Awaiting clean splits'
        if self._mini_hover:
            mini=self._mini_hover
            caption+=f'   ·   Mini {mini}   {gates[mini-1]:,.0f}–{gates[mini]:,.0f} m'
            caption+='   ·   '+self._mini_delta(mini)
        else:
            benchmark=self._session_clock
            caption+='   ·   Purple: car’s all-time best on this track'
            if benchmark and benchmark.best_lap_number is not None:
                caption+=f'   ·   Green: faster than lap {benchmark.best_lap_number}   ·   Yellow: even or slower'
            else:
                caption+='   ·   Green: first session split'
        bar.create_text(5,54,anchor='w',fill=MUTED,text=caption)
        self._draw_bar_highlight()

    def move_car(self,x,z,heading):
        self._car=x,z,heading
        if not len(self._line) or not hasattr(self,'_transform'):return
        if not self._zoomed_mini and self.mode=='follow':
            cx,cz,scale,w,h=self._transform
            self.canvas.move('all',(cx-x)*scale,(z-cz)*scale)
            self.canvas.move('screen_label',(x-cx)*scale,(cz-z)*scale)
            self._transform=x,z,scale,w,h
        self._place_car()

    def _place_car(self):
        cx,cz,scale,w,h=self._transform
        if self.historical and self._replay_frames:
            if self._car_items is None:
                self._car_items=(self.canvas.create_oval(0,0,0,0,fill=LAP_COLOR,outline='white',tags='current_lap_car'),
                                 self.canvas.create_rectangle(0,0,0,0,outline='white',width=2,tags='reference_car'))
            marker=self._car_items[1]
            visible=self._reference_car_visible.get() and self._reference_position is not None
            if visible:
                x,z=self._reference_position
                xx,yy=(x-cx)*scale+w*.5,(cz-z)*scale+h*.5
                self.canvas.coords(marker,xx-8,yy-8,xx+8,yy+8)
            self.canvas.itemconfigure(marker,state='normal' if visible else 'hidden')
            x,z=self._car[:2]
            xx,yy=(x-cx)*scale+w*.5,(cz-z)*scale+h*.5
            self.canvas.coords(self._car_items[0],xx-6,yy-6,xx+6,yy+6)
            self.canvas.itemconfigure(self._car_items[0],state='normal' if self._current_car_visible.get() else 'hidden')
            return
        x,z,heading=self._car
        xx,yy=(x-cx)*scale+w*.5,(cz-z)*scale+h*.5
        dx,dy=math.cos(heading),-math.sin(heading)
        poly=(xx+13*dx,yy+13*dy,xx-8*dx-6.24*dy,yy-8*dy+6.24*dx,
              xx-8*dx+6.24*dy,yy-8*dy-6.24*dx)
        dot=(xx-2,yy-2,xx+2,yy+2)
        if self._car_items is None:
            self._car_items=(self.canvas.create_polygon(*poly,fill=CAR,outline='white',width=1),
                             self.canvas.create_oval(*dot,fill='white',outline=''))
        else:
            self.canvas.coords(self._car_items[0],*poly)
            self.canvas.coords(self._car_items[1],*dot)

    def redraw(self):
        c=self.canvas
        if not c.winfo_exists():return
        c.delete('all')
        self._car_items=None
        self._timing_bar.delete('all')
        w=max(220,c.winfo_width());h=max(160,c.winfo_height())
        if len(self._line)<2:
            c.create_text(w/2,h/2,text='Choose a Reference Lap to display the circuit',
                          fill=MUTED,font=('Segoe UI',11))
            return
        self._sync_original_line_control()
        pad=34.
        if not self._zoomed_mini and self.mode=='follow' and self._car:
            cx,cz,_=self._car
            scale=min((w-2*pad)/180.,(h-2*pad)/180.)
            def xy(x,z):return ((x-cx)*scale+w*.5,h*.5-(z-cz)*scale)
        else:
            if self._zoomed_mini:
                selected_points=self._mini_points(self._zoomed_mini)
                peak=self._lap_errors.get(self._zoomed_mini)
                if peak and peak.position is not None:selected_points=np.vstack((selected_points,peak.position))
                xs,zs=selected_points.T
            else:
                xs,zs=self._line.T
            xmin,xmax=min(xs),max(xs);zmin,zmax=min(zs),max(zs)
            size_x=max(15.,xmax-xmin);size_z=max(15.,zmax-zmin)
            scale=min((w-2*pad)/size_x,(h-2*pad)/size_z)
            if self._zoomed_mini:scale/=1.3
            cx=(xmin+xmax)*.5;cz=(zmin+zmax)*.5
            def xy(x,z):return ((x-cx)*scale+w*.5,h*.5-(z-cz)*scale)
        self._transform=cx,cz,scale,w,h
        self._active_line_legends=set()
        self._draw_sectors(w,h)
        for key,visible,line,color,tag in (
                ('original',self._show_non_adjusted,self._source,'#174490','non_adjusted_reference_line'),
                ('reference',self._show_reference,self._line,PATH,'reference_line')):
            if visible.get() and (key!='original' or self._has_line_adjustments):
                self._draw_metric_line(key,line,self._stations,color,tag)
        if self._show_actual.get():
            self._draw_recorded_line('actual',self._lap_trace,LAP_COLOR if self.historical else 'white',
                                     'actual_lap',
                                     ())
        if self._show_speed_error.get():
            self._draw_speed_error(self._lap_trace)
        legend='   |   '.join(sorted(self._active_line_legends))
        if legend!=self._line_legend.get():self._line_legend.set(legend)
        c.create_line(0,0,0,0,fill='white',width=2,tags='mini_highlight',state='hidden')
        self._draw_track_highlight()
        checkpoints=self._events.get('checkpoint_recovery_waypoints',[])
        collisions=self._events.get('collisions',[])
        for rec in [*checkpoints,*collisions]:
            try:
                p=rec['position'];x,z=xy(float(p['x']),float(p['z']))
            except (KeyError,ValueError,TypeError):continue
            if rec.get('kind')=='collision':
                color='#ff866c'
                marker=c.create_text(x,z,text='💥',fill=color,font=('Segoe UI Emoji',12),tags='checkpoint')
            else:
                marker=c.create_oval(x-5,z-5,x+5,z+5,fill=GATE,outline='white',width=1,tags='checkpoint')
            c.tag_bind(marker,'<Button-3>',lambda e,r=rec:self._checkpoint_menu(e,r))
        self._draw_turns(xy,w,h)
        c.tag_raise('sector_gate')
        c.tag_raise('sector_label')
        c.tag_raise('checkpoint')
        if self._show_reference.get():
            for mini in ((self._zoomed_mini,) if self._zoomed_mini else self._minis):
                if self._zoomed_mini and not self.historical and not self._margins_locked:
                    if self._minis[mini].get("auto_active"):self._draw_margin_arrow(mini,xy)
                    self._draw_handles(mini,xy)
                else:self._draw_margin_arrow(mini,xy)
        else:
            self._margin_drag=None
        if self._car:self._place_car()
        peak=self._lap_errors.get(self._zoomed_mini)
        if peak and peak.position is not None:
            x,y=xy(*peak.position)
            c.create_oval(x-5,y-5,x+5,y+5,fill=error_color(peak.peak),outline='white',tags='peak_error')
            c.create_text(x+(8 if x<w/2 else -8),y-8,text=f'Max {abs(peak.peak):.2f} m {peak.side}',
                          anchor='sw' if x<w/2 else 'se',fill='white',tags='peak_error')
        view=f'Mini-sector {self._zoomed_mini}' if self._zoomed_mini else 'Follow car' if self.mode=='follow' else 'Full circuit'
        self._note.set(f'View: {view}   |   '
                       f'Checkpoints: {len(checkpoints)}   |   Collisions: {len(collisions)}')
        self._inspect_station(self._pointer)
