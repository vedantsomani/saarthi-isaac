"""Original offline foothill town: fictional geography, metres, fixed seed.

The central village is graded flat; the surrounding terrain rises into ridges.
No surveyed geography, downloaded imagery or proprietary asset pack is used.
"""
import math
import random

from .terrain import HeightField
from .world import Cylinder, World

ORIGIN = {"latitude_deg": 30.5, "longitude_deg": 77.5, "altitude_m": 0.0}
START_NED = (-110.0, 0.0, 0.0)
ROADS = [([(-210., -65.), (210., -65.)], 9.),
         ([(-210., 45.), (210., 45.)], 8.),
         ([(-135., -180.), (-135., 180.)], 7.),
         ([(125., -180.), (125., 180.)], 7.),
         ([(0., -180.), (0., -65.)], 6.)]
FIELDS = [(x,y,48.,35., "crop" if (i+j)%2 else "soil")
          for i,x in enumerate((-218.,-160.,-102.,78.,136.,194.))
          for j,y in enumerate((-160.,-210.))]


def terrain_height(x, y):
    # Smooth valley grading and a zero-height perimeter join the existing unbounded ground.
    r = max(abs(x)/275., abs(y)/255.)
    grade = min(1., max(0., (r-1.)/0.8))
    grade = grade*grade*(3.-2.*grade)
    edge = min(1., max(0., (768.-max(abs(x),abs(y)))/96.))
    edge = edge*edge*(3.-2.*edge)
    ridges = (180.*math.exp(-((y-480.)/220.)**2-((x+70.)/620.)**2)
              +115.*math.exp(-((x+505.)/190.)**2-((y-80.)/570.)**2)
              +100.*math.exp(-((x-490.)/170.)**2-((y-180.)/450.)**2))
    detail = 1.+.15*math.sin(x/61.+y/99.)+.09*math.sin(x/27.-y/49.)
    return max(0.,grade*edge*ridges*detail)


def build():
    from .worlds import _box
    rng = random.Random(41017)
    terrain = HeightField(-768.,-768.,12.,tuple(tuple(terrain_height(-768+i*12.,-768+j*12.)
                                                   for i in range(129)) for j in range(129)))
    solids = []
    for row,y in enumerate((-25.,90.)):
        for col,x in enumerate((-190.,-90.,-42.,24.,78.,174.)):
            width,depth = rng.uniform(17,26),rng.uniform(15,22)
            height = (6.4,9.6,6.4,12.8)[(col+row)%4]
            solids.append(_box(f"house_{row}_{col}",x,y,width,depth,0.,height,
                               material=("plaster_sand","plaster_rose","plaster_cream")[(col+row)%3]))
            # Short garden boundaries and a shaded courtyard; the gate faces the road.
            solids.append(_box(f"garden_wall_{row}_{col}",x,y+depth/2+5,width+9,.25,0.,1.1,
                               material="concrete"))
            for side in (-1,1):
                tx,ty = x+side*(width/2+5),y+7
                solids.extend((Cylinder(f"garden_tree_{row}_{col}_{side}_trunk",(tx,ty),.16,0.,3.5,"trunk"),
                               Cylinder(f"garden_tree_{row}_{col}_{side}_crown",(tx,ty),2.2,2.,6.5,"foliage")))
    # Community hall, water tower and market shops give the village distinct landmarks.
    solids.append(_box("community_hall",-52.,155.,54.,25.,0.,9.6,material="plaster_cream"))
    for i in range(5):
        solids.append(_box(f"market_{i}",15.+i*17.,8.,14.,12.,0.,3.8,material="plaster_sand"))
    for x,y in ((178.,151.),(184.,151.),(178.,157.),(184.,157.)):
        solids.append(Cylinder(f"tower_leg_{x}_{y}",(x,y),.5,0.,16.,"concrete"))
    solids.append(Cylinder("village_water_tank",(181.,154.),6.5,15.,21.,"concrete"))
    # Original tree meshes share conservative cylinder proxies with the reference sensors.
    for i in range(210):
        x,y = rng.uniform(-650,650),rng.uniform(-580,650)
        if abs(x)<255 and -245<y<215:
            continue
        h = terrain.height(x,y)
        height = rng.uniform(8.,17.)
        solids.append(Cylinder(f"foothill_tree_{i}_trunk",(x,y),.28,h,h+height*.7,"trunk"))
        solids.append(Cylinder(f"foothill_tree_{i}_crown",(x,y),rng.uniform(2.,3.8),h+height*.32,h+height,"foliage"))
    for i in range(15):
        x,y = -220+i*31.,-89.
        if abs(x)<12:  # keep the launch approach open
            continue
        solids.extend((Cylinder(f"avenue_{i}_trunk",(x,y),.24,0.,5.,"trunk"),
                       Cylinder(f"avenue_{i}_crown",(x,y),2.6,3.,9.,"foliage")))
    for group,(cx,cy) in enumerate(((-340.,230.),(310.,180.),(-310.,-180.),(220.,350.))):
        for index in range(32):
            angle,radius = rng.random()*math.tau,math.sqrt(rng.random())*65
            x,y = cx+radius*math.cos(angle),cy+radius*math.sin(angle)
            h = terrain.height(x,y)
            height = rng.uniform(9,18)
            solids.extend((Cylinder(f"grove_{group}_{index}_trunk",(x,y),.25,h,h+height*.65,"trunk"),
                           Cylinder(f"grove_{group}_{index}_crown",(x,y),rng.uniform(2.5,4),h+height*.35,h+height,"foliage")))
    return World("foothills",solids,extent_m=768.,terrain=terrain,
                 label="Original fictional foothill town; 1.536 km terrain; real metre scale; not surveyed")
