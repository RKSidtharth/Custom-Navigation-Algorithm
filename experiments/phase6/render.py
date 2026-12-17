"""Render an original overhead animation from the logged scan and pose stream."""
from math import cos,sin,pi
from PIL import Image,ImageDraw,ImageFont
import numpy as np
from experiments.phase6.playback import load,OUT,scene,positions

NAVY='#112a40'
TEAL='#008875'
ORANGE='#e1612e'
BLUE='#2557c7'


def font(size,bold=False):
    return ImageFont.truetype('DejaVuSans'+('-Bold' if bold else '')+'.ttf',size)


def render():
    rows = load(50012,2)
    grid,lag,_,paths,_ = scene(50012)
    scale = 30
    def point(x,y):
        return 39+scale*x,106+scale*y
    base = Image.new('RGB',(970,602),'#eff4f6')
    pen = ImageDraw.Draw(base)
    pen.text((24,14),'Forecast MPC    /    Warehouse 50012',font=font(25,True),fill=NAVY)
    pen.text((26,52),'Logged simulation    •    0.50 s scan delay    •    4× playback',font=font(16),fill='#405870')
    for r,c in np.ndindex(grid.shape):
        x,y = point(c,r)
        pen.rectangle((x-15,y-15,x+15,y+15),fill=NAVY if grid._occupancy[r,c] else 'white',outline='#d6e0e8')
    for x,label in [(1,'S'),(21,'G')]:
        pen.text(point(x,7),label,anchor='mm',font=font(21,True),fill=BLUE)
    for i,(label,col) in enumerate([('Rover',TEAL),('Obstacle',ORANGE),('LiDAR returns',BLUE)]):
        x = 32+i*189
        pen.ellipse((x,565,x+12,577),fill=col)
        pen.text((x+20,560),label,font=font(16),fill=NAVY)
    pen.rounded_rectangle((731,91,947,540),radius=14,fill='white')
    frames=[]
    for i,row in enumerate(rows):
        img = base.copy()
        draw = ImageDraw.Draw(img)
        t,x,y,yaw,ex,ey,l,r,v,w,brake = row[:11]
        for j,d in enumerate(row[11:]):
            if not 0<d<7:
                continue
            angle = yaw+2*pi*j/72
            hit = point(x+d*cos(angle),y+d*sin(angle))
            draw.line([point(x,y),hit],fill='#c9dbef')
            u,b = hit
            draw.ellipse((u-2,b-2,u+2,b+2),fill=BLUE)
        if i:
            draw.line([point(*p) for p in rows[:i+1,1:3]],fill=TEAL,width=4)
        for a,b in positions(paths,t):
            X,Y = point(a,b)
            draw.ellipse((X-10.5,Y-10.5,X+10.5,Y+10.5),fill=ORANGE)
        X,Y = point(x,y)
        draw.ellipse((X-11.4,Y-11.4,X+11.4,Y+11.4),fill=TEAL)
        draw.line([(X,Y),(X+10*cos(yaw),Y+10*sin(yaw))],width=3,fill='white')
        for j,(label,value) in enumerate([('Simulated time',f'{t:.2f} s'),('Left wheel',f'{l:+.2f} m/s'),
                ('Right wheel',f'{r:+.2f} m/s'),('Yaw command',f'{w:+.2f} rad/s'),
                ('Position error',f'{100*np.hypot(x-ex,y-ey):.1f} cm')]):
            Y = 113+83*j
            draw.text((751,Y),label,font=font(16),fill='#4f637a')
            draw.text((751,Y+23),value,font=font(21,True),fill=NAVY)
        frames.append(img.quantize(colors=96))
    frames[0].save(OUT/'Rover-replay.gif',save_all=True,append_images=frames[1:],
                   duration=[60]*(len(rows)-1)+[1200],loop=0,disposal=2)


if __name__=='__main__':
    render()
