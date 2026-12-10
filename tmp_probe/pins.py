import gc
import os
import types


def _p(msg):
    with open(os.environ.get("PINS_OUT", "pins.log"), "a") as f:
        f.write(msg + "\n")


def _short(o):
    try:
        r = repr(o)
    except Exception:
        r = "<repr failed>"
    return f"{type(o).__module__}.{type(o).__qualname__} {r[:90]!r}"


def dump_pins(cls, label=""):
    gc.collect()
    stores = [o for o in gc.get_objects() if isinstance(o, cls)]
    _p(f"##PINS {label}: {len(stores)} live stores")
    for i, s in enumerate(stores):
        _p(f"##PINS store {i}: id={id(s):x}")
        seen = {id(s), id(stores)}
        objs = [s]
        paths = [[]]
        for depth in range(10):
            n_objs, n_paths = [], []
            mine = {id(objs), id(paths), id(n_objs), id(n_paths), id(seen)}
            for obj, path in zip(objs, paths):
                for r in gc.get_referrers(obj):
                    if id(r) in seen or id(r) in mine or isinstance(r, types.FrameType):
                        continue
                    seen.add(id(r))
                    n_objs.append(r)
                    n_paths.append(path + [_short(r)])
            if not n_objs:
                break
            for r, p in list(zip(n_objs, n_paths))[:8]:
                _p(f"##PINS   d{depth + 1}: " + "  <-  ".join(p[-2:]))
            keep = [
                (o, p)
                for o, p in zip(n_objs, n_paths)
                if not isinstance(o, (types.ModuleType, type))
            ][:30]
            objs = [o for o, _ in keep]
            paths = [p for _, p in keep]
            del keep
