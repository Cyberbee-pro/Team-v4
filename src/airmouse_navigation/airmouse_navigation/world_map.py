"""Read the supplied SDF for ground-truth OFFLINE tests, not live exploration."""
import math
import xml.etree.ElementTree as ET
import numpy as np
from .planner import Grid


def load_world(path, resolution=.05, omit=()):
    root = ET.parse(path).getroot()
    maze = root.find(".//model[@name='nidar_maze']")
    if maze is None:
        raise ValueError("nidar_maze model absent")
    offset = list(map(float, maze.findtext('pose').split()))
    # Arena plus 1 m launch strip. Bounds are an experiment constraint.
    origin = (-7.55,-8.55)
    shape = (math.ceil((7.55-origin[1])/resolution), math.ceil((7.55-origin[0])/resolution))
    grid = Grid(np.zeros(shape,dtype=np.int8), resolution,origin)
    yy,xx = np.indices(shape)
    x=origin[0]+(xx+.5)*resolution
    y=origin[1]+(yy+.5)*resolution
    allowed = (y >= -7.54) | ((x >= -7.54) & (x <= -6.46))
    # Account for closed outer boundaries even if a raster cell straddles an edge.
    data=grid.data
    for link in maze.findall('link'):
        name=link.attrib['name']
        if name=='launch_area' or name in omit:
            continue
        p=list(map(float,link.findtext('pose').split()))
        cx,cy=p[0]+offset[0],p[1]+offset[1]
        box=link.find('collision/geometry/box/size')
        cyl=link.find('collision/geometry/cylinder/radius')
        if box is not None:
            sx,sy,_=map(float,box.text.split())
            hit=(abs(x-cx)<=sx/2+resolution/2)&(abs(y-cy)<=sy/2+resolution/2)
        elif cyl is not None:
            hit=np.hypot(x-cx,y-cy)<=float(cyl.text)+resolution/math.sqrt(2)
        else:
            raise ValueError(f'Unsupported collision geometry: {name}')
        data[hit]=100
    data[~allowed]=100
    spawn=tuple(map(float,root.findtext('.//include/pose').split()))
    return grid,allowed,spawn
