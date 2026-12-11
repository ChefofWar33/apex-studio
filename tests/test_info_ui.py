from tests.support import APP
import sys
import unittest
from unittest.mock import Mock

@unittest.skipUnless(sys.platform=='win32','Native Windows UI test')
class InfoUITests(unittest.TestCase):
    def test_navigation_copyable_text_and_windowed_scroll(self):
        import tkinter as tk
        from apex_ai.studio_native import ApexStudio
        from apex_ai.selectable_text import install
        from apex_ai.info import sections
        app=ApexStudio.__new__(ApexStudio);tk.Tk.__init__(app);app.withdraw()
        app.geometry('980x650');app._closed=False;app.page='Drive';app.track_map=None
        app._pause_history_replay=Mock();app._drive=Mock();app._tracks=Mock()
        install(app);app._style();app._shell()
        errors=[];app.report_callback_exception=lambda *args:errors.append(args)
        try:
            self.assertIn('Info',app.nav)
            app.nav['Info'].invoke();app.update_idletasks()
            self.assertEqual(app.page,'Info')
            text=app._info_text
            self.assertEqual(str(text.cget('state')),'disabled')
            for title,_ in sections():self.assertIn(title,text.get('1.0','end'))
            before=text.get('1.0','end');text.insert('end','Unwanted edit')
            self.assertEqual(before,text.get('1.0','end'))
            self.assertTrue(app.bind_class('Text','<Control-a>'))
            self.assertTrue(app.bind_class('Text','<Button-3>'))
            for size in ('980x650','1280x835'):
                app.geometry(size);app.update_idletasks()
                self.assertLessEqual(text.winfo_reqwidth(),app.winfo_width())
                app.scroll.canvas.yview_moveto(1.);app.update_idletasks()
                self.assertGreater(app.scroll.canvas.yview()[0],0.)
            app.nav['Tracks'].invoke();app._tracks.assert_called_once_with(None)
            app.nav['Info'].invoke();app.update_idletasks()
            self.assertIn('Controller menu buttons do not cancel automatic driving.',app._info_text.get('1.0','end'))
            self.assertFalse(errors,errors)
        finally:app.destroy()

if __name__=='__main__':unittest.main()
