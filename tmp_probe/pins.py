import gc
import os
import types


def _p(msg):
    with open(os.environ.get('PINS_OUT', 'pins.log'), 'a') as f:
        f.write(msg + '\n')


def _short(o):
    try:
        r = repr(o)
    except Exception:
        r = "<repr failed>"
    return f"{type(o).__module__}.{type(o).__qualname__} {r[:110]!r}"

def dump_pins(cls, label=""):
    gc.collect()
    stores = [o for o in gc.get_objects() if isinstance(o, cls)]
    _p(f"##PINS {label}: {len(stores)} live stores")
    for i, s in enumerate(stores):
        _p(f"##PINS store {i}: id={id(s):x}")
        seen = {id(s), id(stores)}
        frontier = [(s, [])]
        for depth in range(9):
            nxt = []
            for obj, path in frontier:
                for r in gc.get_referrers(obj):
                    if id(r) in seen or r is frontier or r is nxt or isinstance(r, types.FrameType):
                        continue
                    if r is stores or r is seen:
                        continue
                    seen.add(id(r))
                    p = [*path, _short(r)]
                    nxt.append((r, p))
            if not nxt:
                break
            # print only a few distinct chains at this depth, prefer interesting ones
            for obj, p in nxt[:6]:
                _p(f"##PINS   d{depth+1}: " + "  <-  ".join(p[-3:]))
            frontier = [(o, p) for o, p in nxt if not isinstance(o, types.ModuleType)][:25]
