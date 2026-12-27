import schemdraw, schemdraw.elements as elm
schemdraw.config(fontsize=11, lw=1.2, font='DejaVu Sans')
BLUE='#1f5fa5'; TEAL='#16877a'; RED='#c62f3e'; BLK='#222222'; ORG='#e07b00'; PUR='#7b4fb3'; GREY='#9a9a9a'
d=schemdraw.Drawing(show=False)
def L(p,q,c=BLK): d.add(elm.Line().at(p).to(q).color(c))
def path(pts,c=BLK):
    for a,b in zip(pts[:-1],pts[1:]): L(a,b,c)
def box(x0,y0,x1,y1,title,sub=None):
    path([(x0,y0),(x1,y0),(x1,y1),(x0,y1),(x0,y0)])
    d.add(elm.Label().at(((x0+x1)/2,y1+0.45)).label(title,fontsize=13))
    if sub: d.add(elm.Label().at(((x0+x1)/2,y1-0.35)).label(sub,fontsize=9,color='#555555'))
def pin(x,y,name,side,c=BLK,n=0.6,tc='black'):
    if side=='R': L((x,y),(x+n,y),c); d.add(elm.Label().at((x-0.15,y)).label(name,halign='right',valign='center',fontsize=10,color=tc)); return (x+n,y)
    if side=='L': L((x,y),(x-n,y),c); d.add(elm.Label().at((x+0.15,y)).label(name,halign='left',valign='center',fontsize=10,color=tc)); return (x-n,y)
    if side=='B': L((x,y),(x,y-n),c); d.add(elm.Label().at((x,y+0.3)).label(name,fontsize=10,color=tc)); return (x,y-n)
def dot(p): d.add(elm.Dot(radius=0.09).at(p))
def tag(p,txt,direction,c,w=1.7):
    q=(p[0]+(0.5 if direction=='right' else -0.5),p[1]); L(p,q,c)
    t=elm.Tag(width=w,height=0.5).at(q).label(txt,fontsize=9)
    d.add(t.right() if direction=='right' else t.left())
# ---------------- ESP32 (HW-394, 30 pins, USB at the top) ----------------
Y=lambda k: 9.8-0.7*k
box(0,-0.6,4.6,10.9,'ESP32 DevKit (HW-394)','30 pins, USB-C at this end')
left=['3V3','GND','D15','D2','D4','RX2','TX2','D5','D18','D19','D21','RX0','TX0','D22','D23']
right=['VIN','GND','D13','D12','D14','D27','D26','D25','D33','D32','D35','D34','VN','VP','EN']
used_l={'3V3':PUR,'GND':BLK,'D18':TEAL,'D19':TEAL,'D22':TEAL,'D23':TEAL}
used_r={'VIN':ORG,'GND':BLK,'D13':BLUE,'D27':BLUE,'D26':BLUE,'D25':BLUE,'D33':BLUE,'D32':BLUE}
PL={};PR={}
for k,n in enumerate(left):
    if n in used_l: PL[n]=pin(0,Y(k),n,'L',used_l[n])
    else: d.add(elm.Label().at((0.15,Y(k))).label(n,halign='left',valign='center',fontsize=10,color=GREY))
for k,n in enumerate(right):
    if n in used_r: PR[n]=pin(4.6,Y(k),n,'R',used_r[n])
    else: d.add(elm.Label().at((4.45,Y(k))).label(n,halign='right',valign='center',fontsize=10,color=GREY))
tag(PL['3V3'],'3V3','left',PUR); tag(PL['GND'],'GND','left',BLK)
for n,t in [('D18','ENC1_A'),('D19','ENC1_B'),('D22','ENC2_A'),('D23','ENC2_B')]: tag(PL[n],t,'left',TEAL)
# ---------------- L298N ----------------
box(10,2.6,15,10.9,'L298N','dual H-bridge')
conn=[('VIN','+5V out',ORG),('GND','GND',BLK),('D13','ENA',BLUE),('D27','IN1',BLUE),('D26','IN2',BLUE),('D25','IN3',BLUE),('D33','IN4',BLUE),('D32','ENB',BLUE)]
for e,n,c in conn:
    p=pin(10,PR[e][1],n,'L',c); L(PR[e],p,c)
o1=pin(15,9.0,'OUT1','R',RED); o2=pin(15,8.2,'OUT2','R',BLK); o3=pin(15,6.2,'OUT3','R',RED); o4=pin(15,5.4,'OUT4','R',BLK)
v12=pin(11,2.6,'+12V','B',RED); lgnd=pin(12.8,2.6,'GND','B')
# ---------------- motors ----------------
def motor(y_top,title):
    ys=[y_top-0.8-0.8*k for k in range(6)]
    box(21,ys[-1]-0.5,25,y_top,title,'GA25-370 + Hall encoder')
    names=['M+ (red)','M− (white)','VCC (blue)','GND (black)','A (yellow)','B (green)']
    cols=[RED,BLK,PUR,BLK,TEAL,TEAL]
    return [pin(21,y,n,'L',c) for y,n,c in zip(ys,names,cols)]
M1=motor(9.8,'Motor 1 (shoulder)'); M2=motor(3.3,'Motor 2 (elbow)')
L(o1,M1[0],RED); L(o2,M1[1],BLK)
path([o3,(16.3,o3[1]),(16.3,M2[0][1]),M2[0]],RED); path([o4,(16.9,o4[1]),(16.9,M2[1][1]),M2[1]],BLK)
for M,k in [(M1,1),(M2,2)]:
    tag(M[2],'3V3','left',PUR); tag(M[3],'GND','left',BLK); tag(M[4],f'ENC{k}_A','left',TEAL); tag(M[5],f'ENC{k}_B','left',TEAL)
# ---------------- power ----------------
yg=-2.3
path([lgnd,(lgnd[0],yg)]); d.add(elm.Ground().at((lgnd[0],yg)))
yb=-3.4
path([v12,(v12[0],yb),(9.6,yb)],RED)
F=d.add(elm.Fuse().at((9.6,yb)).left().length(2.2).label('fuse 3 A',loc='bottom',fontsize=9).color(RED))
S=d.add(elm.Switch().at(F.end).left().length(2.2).label('ON/OFF',loc='bottom',fontsize=9).color(RED))
L(S.end,(3.6,yb),RED)
B=d.add(elm.BatteryCell().at((3.6,yb)).down().reverse().length(1.4).label('battery\n12 V\n5000 mAh',loc='top',ofst=0.3,fontsize=9))
d.add(elm.Line().at(B.end).down().length(0.3)); d.add(elm.Ground())
d.add(elm.Label().at((3.25,yb-0.1)).label('+',fontsize=11,color=RED))
d.add(elm.Label().at((12.5,12.2)).label('Two-link drawing arm: wiring diagram',fontsize=15))
d.save('wiring.svg'); d.save('wiring.png',dpi=220); d.save('wiring.pdf')
