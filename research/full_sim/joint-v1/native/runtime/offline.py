"""Paired short receding-horizon evaluations using only archived predictions."""
from pathlib import Path
import numpy as np, pandas as pd, ctypes as c, sys
from zipfile import ZipFile

w = Path(__file__).resolve().parent
confirm = "--confirm" in sys.argv
prefix = "M3/" if confirm else ""
P = np.ctypeslib.ndpointer(np.float64, flags="C_CONTIGUOUS")


def bind(so, name, *args):
    f = getattr(so, name)
    f.argtypes = list(args)
    f.restype = None
    return f


sim, mapper, mpc = [c.CDLL(str(w / (s + ".so"))) for s in ("sim", "rebuild", "probe")]
I, V = c.c_int, c.c_void_p
run = bind(sim, "run", I, P, P, P, P, I, I, V, P, I)
begin = bind(mapper, "beginmap")
restart = bind(mapper, "restart")
scan = bind(mapper, "addscan", P, I, P, P, c.c_double, P, V)
change = bind(mpc, "change", P, V)
mode = bind(mpc, "mode", I)
solve = bind(mpc, "solve", I, I, P, P, P, P, P, P)
terms = bind(mpc, "decompose", P, P, P)


sample = bind(mpc, "samples", P)
gradient = bind(mpc, "gradient", P, P, P)
project = bind(mpc, "projection", P, P, P)
