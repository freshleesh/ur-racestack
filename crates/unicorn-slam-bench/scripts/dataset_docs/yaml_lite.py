"""Tiny reader for ROS map yaml files (flat keys, inline or block lists)."""


def load(path):
    out, key = {}, None
    for line in open(path):
        line = line.split('#')[0].rstrip()
        if not line.strip():
            continue
        if line.lstrip().startswith('- ') and key:
            out.setdefault(key, []).append(line.strip()[2:].strip())
            continue
        k, _, v = line.partition(':')
        key, v = k.strip(), v.strip()
        if v.startswith('['):
            out[key] = [x.strip() for x in v.strip('[]').split(',')]
        elif v:
            out[key] = v
        else:
            out[key] = []
    return out
