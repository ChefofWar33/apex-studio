"""Borderless Windows map HUD. Only placement mode accepts mouse input."""
import ctypes
from ctypes import wintypes
import math
import tkinter as tk
import numpy as np
from .v5_sectors import COLORS,rank_split


class MapOverlay(tk.Toplevel):
    width,height=300,220
    clear='#010203'

    def __init__(self,parent,position,save_position):
        super().__init__(parent)
        self.withdraw()
        self.title('APEX circuit overlay')
        self.overrideredirect(True)
        self.attributes('-topmost',True)
        self.attributes('-transparentcolor',self.clear)
        self.canvas=tk.Canvas(self,bg=self.clear,highlightthickness=0)
        self.canvas.pack(fill='both',expand=True)
        self.save_position=save_position
        self.visible=self.moving=False
        self._drag=None
        self._cache=None
        self._transform=None
        self._marker=None
        self.user32=ctypes.windll.user32
        self.position=position or [self.winfo_screenwidth()-self.width-24,24]
        self.geometry(f'{self.width}x{self.height}')
        self.update_idletasks()
        self.hwnd=self.user32.GetParent(self.winfo_id())
        self.canvas.bind('<ButtonPress-1>',self._press)
        self.canvas.bind('<B1-Motion>',self._drag_to)
        self.canvas.bind('<ButtonRelease-1>',self._release)

    def _place(self):
        u=self.user32
        x,y=self.position
        # Recover an overlay saved on a disconnected display.
        rect=wintypes.RECT(x+16,y+16,x+self.width-16,y+self.height-16)
        if not u.MonitorFromRect(ctypes.byref(rect),0):
            x,y=self.winfo_screenwidth()-self.width-24,24
            self.position=[x,y]
        self.geometry(f'{self.width}x{self.height}+{x}+{y}')
        u.SetWindowPos(self.hwnd,-1,x,y,self.width,self.height,0x0010)  # SWP_NOACTIVATE

    def show_map(self,moving=False):
        self.moving=moving
        self.canvas.configure(bg='#132438' if moving else self.clear,cursor='fleur' if moving else '')
        self.update_idletasks()
        style=self.user32.GetWindowLongW(self.hwnd,-20)
        style|=0x08000000|0x00080000|0x80  # NOACTIVATE, LAYERED, TOOLWINDOW
        style=style & ~0x20 if moving else style | 0x20  # TRANSPARENT passes clicks through.
        self.user32.SetWindowLongW(self.hwnd,-20,style)
        self._place()
        # Map the canvas through Tk once; subsequent toggles only show/hide the
        # native window without activation.
        if self.state()=='withdrawn':
            self.deiconify()
            self.update_idletasks()
        self._place()
        self.user32.ShowWindow(self.hwnd,4)  # SW_SHOWNOACTIVATE
        self.visible=True

    def hide_map(self):
        self.user32.ShowWindow(self.hwnd,0)
        self.visible=self.moving=False
        self._drag=None

    def _press(self,event):
        if self.moving:self._drag=(event.x_root-self.position[0],event.y_root-self.position[1])

    def _drag_to(self,event):
        if self._drag:
            self.position=[event.x_root-self._drag[0],event.y_root-self._drag[1]]
            self._place()

    def _release(self,event):
        if self._drag:
            self._drag_to(event)
            self._drag=None
            self.show_map()
            self.save_position(self.position)

    def sync(self,view,manual=False):
        line=view._line
        caption=''
        if manual:
            clock=view.manual_clock
            measured=clock.overlay_times if clock else {}
            deltas={i:ms-view._reference_splits[i] for i,ms in measured.items() if i in view._reference_splits}
            def split_color(i):
                if i not in measured:return COLORS['pending']
                return COLORS[rank_split(i,measured[i],view._reference_splits,clock.best_lap_splits,first_is_green=True,
                                         personal_best=view._record_times(getattr(clock,'car',None)))]
            colors=tuple(split_color(i) for i in range(1,len(view._timing.gates)))
            if clock and clock.last_mini in deltas:
                caption=f'Mini {clock.last_mini}   {deltas[clock.last_mini]/1000:+.3f} s vs reference'
        else:colors=tuple(COLORS[view._splits.get(i,(None,'pending'))[1]] for i in range(1,len(view._timing.gates)))
        if self._cache is not None and self._cache[0] is line and self._cache[1:]==(colors,caption):return
        self._cache=(line,colors,caption)
        c=self.canvas
        c.delete('all')
        self._marker=self._transform=None
        if len(line)<2:
            c.create_text(self.width/2,self.height/2,text='Choose a reference lap',fill='white')
            return
        lo=line.min(axis=0);hi=line.max(axis=0)
        scale=min((self.width-24)/max(1.,hi[0]-lo[0]),(self.height-48)/max(1.,hi[1]-lo[1]))
        center=(hi+lo)/2
        self._transform=(*center,scale)
        for mini,color in enumerate(colors,1):
            points=(view._mini_points(mini)-center)*[scale,-scale]+[self.width/2,self.height/2]
            c.create_line(*points.ravel(),fill=color,width=3)
            idx=min(np.searchsorted(view._stations,view._timing.gates[mini-1]),len(view._normals)-1)
            nx,nz=view._normals[idx]
            x,y=points[0]
            c.create_line(x-3*nx,y+3*nz,x+3*nx,y-3*nz,fill='white')
        self._marker=c.create_polygon(0,0,0,0,0,0,fill='#56baff',outline='white',state='hidden')
        if caption:c.create_text(self.width/2,self.height-10,text=caption,fill=colors[clock.last_mini-1])

    def move_car(self,x,z,heading):
        if self._transform is None:return
        cx,cz,scale=self._transform
        x=(x-cx)*scale+self.width/2
        y=(cz-z)*scale+self.height/2
        dx,dy=math.cos(heading),-math.sin(heading)
        self.canvas.coords(self._marker,x+8*dx,y+8*dy,x-5*dx-4*dy,y-5*dy+4*dx,
                           x-5*dx+4*dy,y-5*dy-4*dx)
        self.canvas.itemconfigure(self._marker,state='normal')
