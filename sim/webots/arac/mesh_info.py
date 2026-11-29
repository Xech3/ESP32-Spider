import zipfile, sys, os, glob, re
import xml.etree.ElementTree as ET

NS = '{http://schemas.microsoft.com/3dmanufacturing/core/2015/02}'

def load(path):
    z = zipfile.ZipFile(path)
    root = ET.fromstring(z.read('3D/3dmodel.model'))
    objs = []
    for obj in root.iter(NS + 'object'):
        mesh = obj.find(NS + 'mesh')
        if mesh is None:
            continue
        vs = [(float(v.get('x')), float(v.get('y')), float(v.get('z')))
              for v in mesh.find(NS + 'vertices')]
        ts = [(int(t.get('v1')), int(t.get('v2')), int(t.get('v3')))
              for t in mesh.find(NS + 'triangles')]
        objs.append((obj.get('name'), vs, ts))
    items = [(i.get('objectid'), i.get('transform')) for i in root.iter(NS + 'item')]
    comps = [c.get('transform') for c in root.iter(NS + 'component')]
    return objs, items, comps

if __name__ == '__main__':
    d = sys.argv[1]
    for f in sorted(glob.glob(os.path.join(d, '*.3mf'))):
        objs, items, comps = load(f)
        for name, vs, ts in objs:
            xs, ys, zs = zip(*vs)
            print(f"{os.path.basename(f):22s} {name:15s} nv={len(vs):6d} nt={len(ts):6d} "
                  f"x[{min(xs):8.2f},{max(xs):8.2f}] y[{min(ys):8.2f},{max(ys):8.2f}] z[{min(zs):8.2f},{max(zs):8.2f}]")
        if any(t for _, t in items) or comps:
            print('   transforms:', items, comps[:3])
