"""Windows setup dependency check."""
import sys
if sys.version_info[:2] != (3, 12):
    raise SystemExit(f"Python 3.12 required, found {sys.version}")
if '--version-only' not in sys.argv:
    import tkinter, numpy, scipy, vgamepad
    from scipy.interpolate import PchipInterpolator

    tcl_version = tkinter.Tcl().eval('info patchlevel')
    print(f'READY: Apex Studio 5.0.7-alpha.1, Tcl {tcl_version}, NumPy {numpy.__version__}, SciPy {scipy.__version__}')
