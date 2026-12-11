"""Line visibility and telemetry colouring shared by live and comparison maps."""
import math
import tkinter as tk
from tkinter import ttk

import numpy as np
from scipy.spatial import cKDTree

from .v5_sectors import load_means, peak_summary, speed_summary, line_distances


METRICS = (
    'Sectors', 'Solid colour', 'Line deviation', 'Sector time',
    'Avg acceleration', 'Max acceleration', 'Current acceleration',
    'Avg deceleration', 'Max deceleration', 'Current deceleration',
    'Avg lateral g', 'Max lateral g', 'Current lateral g',
    'Entry speed', 'Minimum speed', 'Exit speed', 'Max speed', 'Current speed',
    'Avg line error', 'Max line error', 'Margin',
    'Elevation', 'Grade', 'Bank angle',
)
CURRENT_COLUMNS = {'Current acceleration': 24, 'Current deceleration': 25,
                   'Current lateral g': 26, 'Current speed': 3}
LOWER_IS_BETTER = {'Sector time', 'Line deviation', 'Avg line error', 'Max line error'}


def gradient_colour(fraction, low='#f1c75b', high='#c291ff'):
    fraction = min(1., max(0., fraction))
    start, end = bytes.fromhex(low[1:]), bytes.fromhex(high[1:])
    return '#' + bytes(round(a + (b-a)*fraction) for a, b in zip(start, end)).hex()


# Index 0 is missing data; indices 1–41 cover signed differences of −20 to +20 km/h.
SPEED_ERROR_PALETTE = (
    '#9aa5af',
    *(gradient_colour(i/20, '#61b5ff', '#62df97') for i in range(21)),
    *(gradient_colour(i/5, '#62df97', '#f1c75b') for i in range(1, 6)),
    *(gradient_colour(i/15, '#f1c75b', '#ff5e60') for i in range(1, 16)),
)


def performance_colour(fraction):
    from .v5_sectors import COLORS
    fraction=min(1.,max(0.,fraction))
    yellow=COLORS['slower']
    return (gradient_colour(fraction*2.,'#ff5858',yellow) if fraction<=.5
            else gradient_colour((fraction-.5)*2.,yellow,COLORS['ahead of best lap']))


class MapLineControls:
    def _build_line_controls(self, parent):
        self._line_styles = {}
        self._original_line_widgets = []
        self._line_legend = tk.StringVar()
        parent.configure(height=48)
        parent.pack_propagate(False)
        self._line_panel = tk.Frame(self, bg='#101d2d')
        self._lines_button = ttk.Button(parent, text='Lines ▸', command=self._toggle_line_controls)
        self._lines_button.pack(side='left')
        self._line_legend_label = tk.Label(parent, textvariable=self._line_legend, bg='#101d2d',
                                           fg='#a2b3c3', anchor='w', wraplength=750, justify='left')
        self._line_legend_label.pack(side='left', padx=10, fill='x', expand=True)
        # Pack the panel into its own row so it can collapse without disturbing replay controls.
        self._line_panel.pack_forget()
        panel = self._line_panel
        for column, title in enumerate(('Line', 'Colour by', 'Compare with')):
            ttk.Label(panel, text=title).grid(row=0, column=column, sticky='w', padx=6, pady=4)
        entries = [('Current lap', 'actual', self._show_actual),
                   ('Reference lap', 'reference', self._show_reference),
                   ('Non-adjusted reference', 'original', self._show_non_adjusted)]
        metrics = METRICS if self.historical else tuple(m for m in METRICS if m not in CURRENT_COLUMNS)
        comparisons = ('Absolute value', 'Reference lap') if self.historical else (
            'Absolute value', 'Reference lap', 'Session best')
        for row, (label, key, visible) in enumerate(entries, 1):
            metric = tk.StringVar(value='Sectors')
            comparison = tk.StringVar(value='Absolute value')
            self._line_styles[key] = (metric, comparison)
            ttk.Checkbutton(panel, text=label, variable=visible, command=self._line_options_changed).grid(
                row=row, column=0, sticky='w', padx=6, pady=3)
            for column, (variable, options) in enumerate(((metric, metrics), (comparison, comparisons)), 1):
                picker = ttk.Combobox(panel, textvariable=variable, values=options, state='readonly', width=22)
                picker.grid(row=row, column=column, sticky='ew', padx=6, pady=3)
                picker.bind('<<ComboboxSelected>>', self._line_options_changed)
            if key == 'original':
                self._original_line_widgets = panel.grid_slaves(row=row)
        row = len(entries) + 1
        self._show_speed_error=tk.BooleanVar(value=False)
        ttk.Checkbutton(panel,text='Speed difference (actual − target)',variable=self._show_speed_error,
                        command=self.redraw).grid(row=row,column=0,columnspan=2,sticky='w',padx=6)
        row+=1
        if self.historical:
            ttk.Checkbutton(panel, text='Current lap car', variable=self._current_car_visible,
                            command=self.redraw).grid(row=row, column=0, sticky='w', padx=6)
            ttk.Checkbutton(panel, text='Reference car', variable=self._reference_car_visible,
                            command=self.redraw).grid(row=row, column=1, sticky='w', padx=6)
        self._sync_original_line_control()

    def _sync_original_line_control(self):
        self._has_line_adjustments = bool(np.any(np.abs(getattr(self, '_offsets', ())) > 1e-6))
        for widget in self._original_line_widgets:
            if self._has_line_adjustments:widget.grid()
            else:widget.grid_remove()

    def _toggle_line_controls(self):
        if self._line_panel.winfo_manager():
            self._line_panel.pack_forget()
            self._lines_button.configure(text='Lines ▸')
        else:
            self._line_panel.pack(fill='x', after=self._line_controls_row, padx=8, pady=4)
            self._lines_button.configure(text='Lines ▾')

    def _line_options_changed(self, event=None):
        self.redraw()

    def _line_dataset(self, key):
        clock = self._session_clock
        if key in ('reference', 'original'):
            return (self._reference_loads, self._reference_speeds,
                    getattr(self, '_reference_errors', {}), self._reference_splits,
                    getattr(self, '_reference_frames', None))
        if key == 'baseline':
            return (clock.best_loads if clock else {}, clock.best_speeds if clock else {},
                    clock.best_line_errors if clock else {}, clock.best_lap_splits if clock else {},
                    None)
        return (self._lap_loads, self._lap_speeds, self._lap_errors,
                {mini: split[0] for mini, split in self._splits.items() if isinstance(mini, int)},
                self._replay_frames[0] if self.historical and self._replay_frames else None)

    def _metric_values(self, key, metric, stations, errors=None):
        surface_channels = {'Elevation': 'elevation', 'Grade': 'grade', 'Bank angle': 'bank'}
        if metric in surface_channels:
            surface = getattr(self, '_surface', None)
            if surface is None:return np.full(len(stations), np.nan)
            return np.interp(stations, surface.stations, getattr(surface, surface_channels[metric]))
        loads, speeds, line_errors, splits, frames = self._line_dataset(key)
        if metric in CURRENT_COLUMNS:
            if frames is None or not len(frames):
                return np.full(len(stations), np.nan)
            return np.interp(stations, frames[:,7], frames[:,CURRENT_COLUMNS[metric]],
                             left=np.nan, right=np.nan)
        if metric == 'Line deviation':
            if errors is not None:
                return np.abs(errors)
            if frames is not None and len(frames):
                return np.abs(np.interp(stations, frames[:,7], frames[:,5], left=np.nan, right=np.nan))
            # Reference geometry is displaced by the editable margin.
            return np.abs(np.interp(stations, self._stations, self._offsets)) if key == 'original' else np.zeros(len(stations))
        values = []
        for mini in range(1, len(self._timing.gates)):
            averages = load_means(loads, mini)
            peaks = peak_summary(loads, speeds, mini)
            velocity = speed_summary(speeds, mini)
            distances = line_distances(line_errors, mini)
            stats = dict(zip(('Avg acceleration','Avg deceleration','Avg lateral g'), averages))
            stats.update(zip(('Max acceleration','Max deceleration','Max speed','Max lateral g'), peaks))
            stats.update(zip(('Entry speed','Minimum speed','Exit speed'), velocity))
            stats.update(zip(('Avg line error','Max line error'), distances))
            stats['Sector time'] = splits.get(mini)/1000 if splits.get(mini) is not None else None
            stats['Margin'] = self._minis.get(mini, {}).get('margin_m', 0.)
            value = stats.get(metric)
            values.append(np.nan if value is None else value)
        indices = np.clip(np.searchsorted(self._timing.gates, stations, side='right')-1, 0, len(values)-1)
        return np.asarray(values)[indices]

    def _draw_metric_line(self, key, points, stations, solid, tag, dash=(), errors=None):
        from .v5_track_map_view import ERROR_COLORS
        dash=()
        metric, comparison = (variable.get() for variable in self._line_styles[key])
        cx, cz, scale, width, height = self._transform
        coordinates = np.column_stack(((points[:,0]-cx)*scale+width*.5, (cz-points[:,1])*scale+height*.5))
        if len(coordinates) < 2:
            return
        if metric == 'Solid colour':
            self.canvas.create_line(*coordinates.ravel(), fill=solid, width=2, dash=dash, tags=tag)
            return
        if metric == 'Sectors':
            from .v5_sectors import COLORS
            # Use timing status directly; comparison settings do not alter sector colours.
            indices = np.clip(np.searchsorted(self._timing.gates, stations[1:], side='right'),
                              1, len(self._timing.gates)-1)
            palette = [COLORS[self._splits.get(int(mini), (None, 'pending'))[1]]
                       for mini in indices]
            boundaries = [0] + [i for i in range(1, len(palette))
                                if palette[i] != palette[i-1]] + [len(palette)]
            for start, end in zip(boundaries, boundaries[1:]):
                part = coordinates[start:end+1]
                if part[:,0].max()<0 or part[:,0].min()>width or part[:,1].max()<0 or part[:,1].min()>height:
                    continue
                self.canvas.create_line(*part.ravel(), fill=palette[start],
                                        width=2, dash=(), tags=tag)
            return
        values = self._metric_values(key, metric, stations, errors)
        compared = comparison != 'Absolute value'
        if compared:
            target = 'reference' if comparison == 'Reference lap' else 'baseline'
            values = values - self._metric_values(target, metric, stations)
        # Every line uses the same scale, calculated from all available recordings.
        scale_values = [values]
        for other in (('reference', 'actual') if self.historical else ('reference', 'baseline', 'actual')):
            sample_stations = np.asarray(self._timing.gates[:-1])
            if metric in CURRENT_COLUMNS or metric == 'Line deviation':
                frames = self._line_dataset(other)[4]
                if frames is not None and len(frames):sample_stations = frames[:,7]
            sample = self._metric_values(other, metric, sample_stations)
            if compared:sample = sample-self._metric_values(target, metric, sample_stations)
            scale_values.append(sample)
        finite = np.concatenate(scale_values)
        finite = finite[np.isfinite(finite)]
        low, high = (float(finite.min()), float(finite.max())) if finite.size else (0.,0.)
        extent = max(abs(low), abs(high), .000001)
        palette = []
        for value in values[1:]:
            if not math.isfinite(value):
                palette.append('#a2b3c3')
            elif compared:
                gain = -value if metric in LOWER_IS_BETTER else value
                palette.append(performance_colour(.5+.5*gain/extent))
            elif metric in ('Line deviation', 'Avg line error', 'Max line error'):
                palette.append(ERROR_COLORS[int(min(3., abs(value))*10)])
            else:
                fraction = (value-low)/(high-low) if high>low else .5
                if metric in LOWER_IS_BETTER:fraction=1.-fraction
                palette.append(performance_colour(round(fraction*30)/30))
        boundaries = [0] + [i for i in range(1,len(palette)) if palette[i]!=palette[i-1]] + [len(palette)]
        for start, end in zip(boundaries, boundaries[1:]):
            part = coordinates[start:end+1]
            if part[:,0].max()<0 or part[:,0].min()>width or part[:,1].max()<0 or part[:,1].min()>height:
                continue
            self.canvas.create_line(*part.ravel(), fill=palette[start], width=2, dash=dash, tags=tag)
        unit = {'Elevation':'m', 'Grade':'%', 'Bank angle':'°'}.get(metric)
        if unit is None:
            unit = 'km/h' if 'speed' in metric else 's' if metric=='Sector time' else 'm' if metric in (
                'Line deviation','Avg line error','Max line error','Margin') else 'g'
        if compared:
            legend = f'{metric} Δ ({unit}) · Red = worse · Yellow = equal · Green = better · ±{extent:.2f}'
        elif metric in ('Line deviation','Avg line error','Max line error'):
            legend = f'{metric} · Green ≤1 m · Yellow 2 m · Red ≥3 m'
        else:
            first,last=(high,low) if metric in LOWER_IS_BETTER else (low,high)
            legend = f'{metric} · Red {first:.2f} → Yellow → Green {last:.2f} {unit}'
        self._active_line_legends.add(legend)

    def _draw_speed_error(self,trace):
        cx,cz,scale,width,height=self._transform
        self._active_line_legends.add('Actual − target (km/h) · Blue ≤−20 · Green 0 · Yellow +5 · Red ≥+20 · Grey unavailable')
        for segment in trace:
            if len(segment)<6:continue
            points=np.frombuffer(segment,dtype=np.float64).reshape(-1,3)
            delta=np.asarray(getattr(segment,'speed_delta',()),dtype=float)
            if len(delta)!=len(points):delta=np.full(len(points),np.nan)
            colours=np.where(np.isfinite(delta),1+np.rint(np.clip(np.nan_to_num(delta),-20,20))+20,0).astype(int)[1:]
            coords=np.column_stack(((points[:,0]-cx)*scale+width*.5,(cz-points[:,1])*scale+height*.5))
            edges=np.r_[0,np.flatnonzero(np.diff(colours))+1,len(colours)]
            for start,end in zip(edges[:-1],edges[1:]):
                part=coords[start:end+1]
                if part[:,0].max()<0 or part[:,0].min()>width or part[:,1].max()<0 or part[:,1].min()>height:continue
                self.canvas.create_line(*part.ravel(),fill=SPEED_ERROR_PALETTE[colours[start]],width=2,tags='speed_error_line')

    def _draw_recorded_line(self, key, trace, solid, tag, dash=()):
        if not trace:return
        tree = cKDTree(self._source)
        for segment in trace:
            if len(segment)<6:continue
            points = np.frombuffer(segment, dtype=np.float64).reshape(-1,3)
            indices = tree.query(points[:,:2])[1]
            self._draw_metric_line(key, points[:,:2], self._stations[indices], solid, tag,
                                   dash, errors=points[:,2])
