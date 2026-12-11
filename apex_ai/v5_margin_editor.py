"""Edit a mini sector's lateral margin from the map or a numeric field."""
import math
import tkinter as tk
from tkinter import messagebox, ttk

import numpy as np

from .v5_track import MAX_CHECKPOINT_MARGIN_M as LIMIT, checkpoint_bend


def number(text, lo, hi):
    try:
        value = float(text)
        if math.isfinite(value) and lo <= value <= hi:
            return value
    except ValueError:
        pass
    raise ValueError(f'Enter a number between {lo:g} and {hi:g}.')


def margin_anchor(record):
    profile = record.get('profile') or []
    if profile:
        peak = max(profile, key=lambda p: abs(p['ratio']))
        if peak['ratio']:
            return peak['s_m'], peak['ratio']
    return record['s_m'], 1.


class MarginEditor:
    def _margin_values(self, mini):
        rec = self._minis[mini]
        station, ratio = margin_anchor(rec)
        signed = rec['margin_m'] * ratio * (1 if rec['direction']=='left' else -1)
        bend = checkpoint_bend(self._stations,self._curvature,self._length,self._closed,station)
        return station, signed, bend

    def _save_margin(self, path, mini, value, owner=None):
        if (path!=self._controls_file or mini!=self._zoomed_mini or self.historical
                or self._margins_locked or not self._show_reference.get()):
            return
        if owner is not None:
            self._change_checkpoint(path,f'mini_{owner}','margin',{'exit_join_m':value})
            return
        rec = self._minis[mini]
        station, ratio = margin_anchor(rec)
        peak = value / ratio
        changes = dict(s_m=station,margin_m=abs(peak),direction='left' if peak>=0 else 'right')
        # Old all-zero profiles contain no usable relative shape.
        if 'profile' in rec and not any(p['ratio'] for p in rec['profile']):
            changes['profile'] = [dict(s_m=station,ratio=1.,additive=True)]
        self._change_checkpoint(path,rec['id'],'margin',changes)

    def _join_values(self,owner):
        station=self._timing.gates[owner]
        signed=self._minis[owner].get('exit_join_m')
        if signed is None:signed=float(np.interp(station,self._stations,self._manual_offsets))
        bend=checkpoint_bend(self._stations,self._curvature,self._length,self._closed,station)
        return signed,bend

    def _edit_mini(self, mini, owner=None):
        if not mini or self.historical or self._margins_locked or not self._show_reference.get():return
        path = self._controls_file
        if owner is None:
            _, signed, bend = self._margin_values(mini)
            title=f'Mini-sector {mini} margin'
        else:
            signed,bend=self._join_values(owner)
            title=f'Boundary {owner} / {owner%len(self._minis)+1} margin'
        sides = ('Inside','Outside') if bend else ('Left','Right')
        inward = bend or 1
        dlg = tk.Toplevel(self)
        dlg.title(title)
        dlg.transient(self.winfo_toplevel())
        frame = ttk.Frame(dlg,padding=12)
        frame.pack()
        ttk.Label(frame,text=f'Margin (0–{LIMIT:g} m)').grid(row=0,column=0,padx=5)
        entry = ttk.Entry(frame,width=10)
        entry.insert(0,str(abs(signed)))
        entry.grid(row=0,column=1)
        side = tk.StringVar(dlg,value=sides[int(signed*inward<0)])
        for col,label in enumerate(sides):
            ttk.Radiobutton(frame,text=label,variable=side,value=label).grid(row=1,column=col,pady=6)
        def apply(event=None):
            try:value=number(entry.get(),0,LIMIT)
            except ValueError as exc:
                messagebox.showerror(title,str(exc),parent=dlg)
                return
            target=value*inward*(1 if side.get()==sides[0] else -1)
            if target!=signed or (owner is not None and 'exit_join_m' not in self._minis[owner]):
                self._save_margin(path,mini,target,owner)
            dlg.destroy()
        ttk.Button(frame,text='Apply',command=apply).grid(row=2,columnspan=2)
        dlg.bind('<Return>',apply)
        dlg.bind('<Escape>',lambda e:dlg.destroy())
        dlg.grab_set()
        entry.focus_set()
        entry.selection_range(0,'end')

    def _draw_handles(self,mini,xy):
        self._margin_handles={}
        station,signed,bend=self._margin_values(mini)
        self._draw_offset_arrow(xy,'editable_margin',station,signed,bend,None)
        gates=self._timing.gates
        count=len(gates)-1
        for index,gate in enumerate((mini-1,mini)):
            if gate in (0,count) and not self._closed:continue
            owner=gate or count
            station=gates[gate]
            signed,bend=self._join_values(owner)
            tag=f'join_{owner}'
            tx,ty=self._draw_offset_arrow(xy,tag,station,signed,bend,owner)
            if self._margin_drag and self._margin_drag['tag']==tag:signed=self._margin_drag['value']
            side=('inside' if signed*bend>=0 else 'outside') if bend else ('left' if signed>=0 else 'right')
            link=self._boundary_links[index]
            self._boundary_owners[index]=owner
            text=f'Margin {abs(signed):.2f} m {side}'
            auto=float(np.interp(station,self._stations,self._offsets-self._manual_offsets))
            if abs(auto)>=.005:
                total=float(np.clip(signed+auto,-LIMIT,LIMIT))
                total_side=('inside' if total*bend>=0 else 'outside') if bend else ('left' if total>=0 else 'right')
                text+=f' · With auto {abs(total):.2f} m {total_side}'
            link.configure(text=text)
            width,height=link.winfo_reqwidth(),link.winfo_reqheight()
            w,h=self.canvas.winfo_width(),self.canvas.winfo_height()
            left=tx+8 if tx+8+width<=w else tx-width-8
            self.canvas.create_window(max(0,min(left,w-width)),max(0,min(ty-height/2,h-height)),
                                      window=link,anchor='nw',tags='boundary_margin_label')

    def _draw_offset_arrow(self,xy,tag,station,signed,bend,owner):
        drag=self._margin_drag
        x,y=xy(*(np.interp(station,self._stations,axis) for axis in self._line.T))
        nx,nz=(np.interp(station,self._stations,axis) for axis in self._normals.T)
        norm=math.hypot(nx,nz) or 1.
        normal=(nx/norm,-nz/norm)
        self._margin_handles[tag]=(signed,normal,owner)
        active=drag and drag['tag']==tag
        if active:signed=drag['value']
        length=math.copysign(12+12*abs(signed),signed or bend or 1)
        tx,ty=x+normal[0]*length,y+normal[1]*length
        self.canvas.create_line(x,y,tx,ty,fill='#56baff' if owner is None else '#e8c77b',
                                width=3,arrow='last',tags=('margin_arrow',tag))
        if active and owner is None:
            side=('inside' if signed*bend>=0 else 'outside') if bend else ('left' if signed>=0 else 'right')
            self.canvas.create_text(tx+6,ty,text=f'{abs(signed):.2f} m {side}',fill='white',
                                    anchor='w',state='disabled')
        return tx,ty

    def _start_margin_drag(self,event):
        mini=self._zoomed_mini
        if not mini or self.historical or self._margins_locked or not self._show_reference.get():return
        tag=next((t for t in self.canvas.gettags('current') if t in self._margin_handles),None)
        if tag is None:return
        signed,normal,owner=self._margin_handles[tag]
        self._margin_drag=dict(mini=mini,path=self._controls_file,x=event.x,y=event.y,
                               tag=tag,owner=owner,normal=normal,initial=signed,value=signed)
        return 'break'

    def _move_margin_drag(self,event):
        drag=self._margin_drag
        if not drag:return
        if drag['mini']!=self._zoomed_mini or drag['path']!=self._controls_file or self._margins_locked:
            self._margin_drag=None
            return
        nx,ny=drag['normal']
        pixels=(event.x-drag['x'])*nx+(event.y-drag['y'])*ny
        drag['value']=(drag['initial'] if abs(pixels)<2 else
                       float(np.clip(drag['initial']+pixels/12,-LIMIT,LIMIT)))
        self.redraw()
        return 'break'

    def _end_margin_drag(self,event):
        if not self._margin_drag:return
        self._move_margin_drag(event)
        drag=self._margin_drag
        self._margin_drag=None
        if drag and drag['value']!=drag['initial']:
            self._save_margin(drag['path'],drag['mini'],drag['value'],drag['owner'])
        else:self.redraw()
        return 'break'
