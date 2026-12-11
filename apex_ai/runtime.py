"""Protected in-process runtime for the integrated controller.

Virtual pad controls are restricted to race telemetry; menu-navigation
keyboard injection is disabled. A is reserved for upshift in an active race.
No event restart or menu-navigation state machine is activated.
"""
from __future__ import annotations
import _thread
import importlib.util
from pathlib import Path
import sys
import threading
import time
sys.path.insert(0,str(Path(__file__).resolve().parent.parent))

def watch_stop(path):
    while not path.exists(): time.sleep(0.07)
    _thread.interrupt_main()

def guard_gamepad():
    """Compatibility hook: A must remain available for upshifting.

    Menu safety is enforced by the live engine's race/focus gating and the
    lack of menu-navigation code. This cannot guarantee what a game does
    with an A press during a results-screen transition.
    """
    return None

def main():
    argv=sys.argv[1:]
    if len(argv)<5 or argv[0]!='--stop-file' or '--' not in argv:
        print('Invalid APEX runtime arguments',file=sys.stderr); return 2
    split=argv.index('--')
    stop_file=Path(argv[1])
    engine_path=Path(argv[split+1]).resolve()
    if not engine_path.is_file():
        print('Driving engine not found',file=sys.stderr);return 2
    sys.path.insert(0,str(engine_path.parent))
    sys.argv=[str(engine_path)]+argv[split+2:]
    if any(a in ('--afk','--recover','--recover-keys') for a in sys.argv):
        print('Menu recovery is unsupported in APEX AI',file=sys.stderr);return 2
    threading.Thread(target=watch_stop,args=(stop_file,),daemon=True).start()
    try:
        guard_gamepad()
        if engine_path.name=='v5_driver.py' and engine_path.parent.name=='apex_ai':
            from apex_ai import v5_driver as module
        else:
            spec=importlib.util.spec_from_file_location('apex_integrated_driver',engine_path)
            module=importlib.util.module_from_spec(spec)
            spec.loader.exec_module(module)
            module.key_enter=lambda:None
            module._send_enter=lambda:None
        print('[apex] Race-only virtual pad enabled. Simple Manual: A up, X down, no clutch.',flush=True)
        return module.main() or 0
    except KeyboardInterrupt:
        print('[apex] Controller stopped safely.',flush=True);return 0
    except SystemExit as exc:
        return exc.code if isinstance(exc.code,int) else 0
if __name__=='__main__': raise SystemExit(main())
