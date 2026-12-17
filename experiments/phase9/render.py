"""Paired view of hidden simulation state and the map built from raw ranges."""
import csv
from math import sin,cos,pi
import numpy as np
from PIL import Image,ImageDraw,ImageFont
from experiments.phase8.prepare import warehouse,scenario
from experiments.phase9.report import OUT

NAVY='#162e43'
TEAL='#008675'
RED='#d95024'
PURPLE='#713d9e'
GRAY='#bccbd4'
S=22


def font(n,bold=False):
    return ImageFont.truetype('DejaVuSans'+('-Bold' if bold else '')+'.ttf',n)


def render(seed=97001):
    layout=12+seed%4
    grid,_=warehouse(layout)
    paths=np.array(scenario(seed,layout)[6:]).reshape(-1,62)
    logs=OUT/'logs'
    scans={float(r[0]):list(map(float,r)) for r in csv.reader((logs/f'{seed}_ranges.csv').read_text().splitlines())}
    rows=list(csv.reader((logs/f'{seed}_state.csv').read_text().splitlines()))
    base=Image.new('RGB',(1100,552),'#eff4f7')
    d=ImageDraw.Draw(base)
    d.text((24,13),'Mapping from raw LiDAR',font=font(28,True),fill=NAVY)
    d.text((24,56),f'Warehouse {seed}    /    72 beams    /    250 ms scan delay    /    4× replay',font=font(17),fill='#48647b')
    d.text((25,96),'Simulation truth',font=font(20,True),fill=NAVY)
    d.text((570,96),'Rover estimate',font=font(20,True),fill=NAVY)
    for j,(color,label) in enumerate([(TEAL,'Rover'),(RED,'Obstacle'),(PURPLE,'Estimated track'),(NAVY,'Shelf or wall'),(GRAY,'Unknown')]):
        x=30+j*210
        d.rectangle((x,481,x+15,496),fill=color)
        d.text((x+23,478),label,font=font(16),fill=NAVY)
    d.text((25,516),'Blue points are measured returns. Purple cells show predicted occupancy over the next second.',font=font(16),fill=NAVY)

    def xy(x,y,k):
        return 35+k*546+x*S,139+y*S
    def cell(d,c,r,k,color):
        x,y=xy(c,r,k)
        d.rectangle((x-11,y-11,x+11,y+11),fill=color,outline='#d9e3eb' if color!=NAVY else '#2a4256')
    for r,c in np.ndindex(grid.shape):
        cell(d,c,r,0,NAVY if grid[r,c] else 'white')
    frames=[]
    for i in range(0,len(rows),2):
        row=np.array(rows[i],float)
        t,x,y,yaw,ex,ey,last=row[:7]
        image=base.copy()
        d=ImageDraw.Draw(image)
        d.text((946,23),f'{t:05.2f} s',font=font(24,True),fill=TEAL)
        evidence=row[7:352].reshape(15,23)
        dyn=row[352:697].reshape(15,23)
        for r,c in np.ndindex(grid.shape):
            e=evidence[r,c]
            color=NAVY if r in (0,14) or c in (0,22) or e>=4 else ('white' if e<0 else GRAY)
            if dyn[r,c]>0 and color!=NAVY:
                color='#d8bced'
            cell(d,c,r,1,color)
        if last>=0:
            z=scans[last*.25]
            for j,a in enumerate(z[4:]):
                if a<0 or a>=7:
                    continue
                angle=z[3]+2*pi*j/72
                u,v=xy(z[1]+a*cos(angle),z[2]+a*sin(angle),1)
                d.ellipse((u-2,v-2,u+2,v+2),fill='#2968d1')
        for path in paths:
            u,v=xy(path[0],np.interp(t,np.arange(61),path[1:]),0)
            d.ellipse((u-8,v-8,u+8,v+8),fill=RED)
        for ident,a,b,seen in row[697:].reshape(-1,4):
            u,v=xy(a,b,1)
            d.ellipse((u-8,v-8,u+8,v+8),outline=PURPLE,width=3)
            d.text((u+8,v-16),str(int(ident)),font=font(13,True),fill=PURPLE)
        for k in (0,1):
            u,v=xy(21,7,k)
            d.text((u,v),'G',font=font(16,True),fill='#335da2',anchor='mm')
            trail=[xy(float(z[1+3*k]),float(z[2+3*k]),k) for z in rows[:i+1]]
            if i:
                d.line(trail,fill=TEAL,width=3)
            u,v=trail[-1]
            d.ellipse((u-8,v-8,u+8,v+8),fill=TEAL)
        frames.append(image.quantize(96))
    frames[0].save(OUT/'LiDAR-replay.gif',save_all=True,append_images=frames[1:],
                   duration=[120]*(len(frames)-1)+[1200],loop=0,disposal=2)


if __name__=='__main__':
    render()
