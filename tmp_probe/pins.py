import gc, sys, types

def _short(o):
    try:
        r = repr(o)
    except Exception:
        r = "<repr failed>"
    return f"{type(o).__module__}.{type(o).__qualname__} {r[:110]!r}"

def dump_pins(cls, label=""):
    gc.collect()
    stores = [o for o in gc.get_objects() if isinstance(o, cls)]
    print(f"##PINS {label}: {len(stores)} live stores", flush=True)
    for i, s in enumerate(stores):
        print(f"##PINS store {i}: id={id(s):x}", flush=True)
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
                    p = path + [_short(r)]
                    nxt.append((r, p))
            if not nxt:
                break
            # print only a few distinct chains at this depth, prefer interesting ones
            for obj, p in nxt[:6]:
                print(f"##PINS   d{depth+1}: " + "  <-  ".join(p[-3:]), flush=True)
            frontier = [(o, p) for o, p in nxt if not isinstance(o, (types.ModuleType,))][:25]
