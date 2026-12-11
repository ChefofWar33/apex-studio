"""Copyable read-only text without changing the application's layout."""
import tkinter as tk
from tkinter import ttk


def install(root):
    def clipboard(value):
        if value:
            root.clipboard_clear()
            root.clipboard_append(value)

    def copy_text(event):
        try:
            clipboard(event.widget.get('sel.first', 'sel.last'))
        except tk.TclError:
            pass
        return 'break'

    def select_all(widget):
        widget.tag_add('sel', '1.0', 'end-1c')
        return 'break'

    def text_menu(event):
        widget = event.widget
        menu = tk.Menu(widget, tearoff=False)
        menu.add_command(label='Copy', accelerator='Ctrl+C',
                         command=lambda: copy_text(type('Event', (), {'widget': widget})()))
        menu.add_command(label='Select all', accelerator='Ctrl+A',
                         command=lambda: select_all(widget))
        try:
            menu.tk_popup(event.x_root, event.y_root)
        finally:
            menu.grab_release()
            menu.destroy()
        return 'break'

    def activate(event):
        label = event.widget
        variable = label.cget('textvariable')
        value = label.getvar(variable) if variable else label.cget('text')
        if not value:
            return
        previous = getattr(root, '_selection_overlay', None)
        if previous is not None and previous.winfo_exists():
            previous.destroy()
        themed = isinstance(label, ttk.Label)
        style = ttk.Style(label)
        def option(key, fallback):
            if themed:
                return label.cget(key) or style.lookup(label.cget('style') or 'TLabel', key) or fallback
            return label.cget(key) or fallback
        overlay = tk.Text(label, font=option('font', 'TkDefaultFont'),
                          bg=option('background', '#09111d'), fg=option('foreground', '#ecf5ff'),
                          relief='flat', borderwidth=0, highlightthickness=0,
                          wrap='word' if label.cget('wraplength') else 'none',
                          cursor='xterm', exportselection=False, padx=0, pady=0,
                          selectbackground='#294f78', selectforeground='white')
        root._selection_overlay = overlay
        overlay.insert('1.0', value)
        overlay.configure(state='disabled')
        overlay.place(x=0, y=0, relwidth=1, relheight=1)
        overlay.update_idletasks()
        overlay.mark_set('selection_start', f'@{event.x},{event.y}')
        overlay.focus_set()
        overlay.bind('<Escape>', lambda e: overlay.destroy())
        overlay.bind('<FocusOut>', lambda e: overlay.destroy())
        overlay.bind('<Control-a>', lambda e: select_all(overlay))
        overlay.event_generate('<Button-1>', x=event.x, y=event.y)
        return 'break'

    def drag_label(event):
        overlay = getattr(root, '_selection_overlay', None)
        if overlay is not None and overlay.winfo_exists():
            end = overlay.index(f'@{event.x_root-overlay.winfo_rootx()},{event.y_root-overlay.winfo_rooty()}')
            start = overlay.index('selection_start')
            overlay.tag_remove('sel', '1.0', 'end')
            if overlay.compare(start, '<', end):
                overlay.tag_add('sel', start, end)
            else:
                overlay.tag_add('sel', end, start)
        return 'break'

    def copy_rows(event):
        table = event.widget
        clipboard('\n'.join('\t'.join(map(str, table.item(row, 'values')))
                            for row in table.selection()))
        return 'break'

    for kind in ('Label', 'TLabel'):
        root.bind_class(kind, '<Button-1>', activate, add='+')
        root.bind_class(kind, '<B1-Motion>', drag_label, add='+')
    root.bind_class('Text', '<Control-c>', copy_text)
    root.bind_class('Text', '<Control-a>', lambda e: select_all(e.widget))
    root.bind_class('Text', '<Button-3>', text_menu, add='+')
    root.bind_class('Treeview', '<Control-c>', copy_rows, add='+')
