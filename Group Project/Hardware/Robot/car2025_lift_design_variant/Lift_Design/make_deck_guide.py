import site,json,csv
from pathlib import Path
site.addsitedir(r'C:\Users\pc\AppData\Local\Temp\codex_dase_cad_deps')
from reportlab.pdfgen import canvas
from reportlab.lib.units import mm
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.lib.colors import HexColor
import fitz

out=Path(__file__).resolve().parent
holes=sorted(json.loads((out/'deck_holes.json').read_text()),key=lambda h:(h['diameter_mm'],h['x_mm'],h['z_mm']))
pdfmetrics.registerFont(TTFont('YH',r'C:\Windows\Fonts\msyh.ttc',subfontIndex=0))
pdfmetrics.registerFont(TTFont('YHB',r'C:\Windows\Fonts\msyhbd.ttc',subfontIndex=0))
pdf=out/'第二层板孔位与走线图.pdf'
c=canvas.Canvas(str(pdf),pagesize=(297*mm,210*mm));c.setTitle('第二层板孔位与走线图 - 200×110×4 mm')
def txt(x,y,t,size=10,bold=False,color='#20344b'):
 c.setFillColor(HexColor(color));c.setFont('YHB' if bold else 'YH',size);c.drawString(x*mm,y*mm,t)
def header(n,title,sub):
 c.setFillColor(HexColor('#19354b'));c.rect(0,187*mm,297*mm,23*mm,fill=1,stroke=0)
 txt(16,197,title,17,True,'#ffffff');txt(16,190,sub,8,False,'#d5e5ee')
 txt(16,9,'DASE 7503 | 500 g 课程样机 | 单位 mm | 2026-11-20',8)
 txt(270,9,str(n)+' / 2',8)
header(1,'第二层板 · 孔位与走线路径','俯视；X+ 朝向摄像头。原点为底板中心；对应装配横向坐标为 Z。')
cx,cy=148.5,99
def point(x,z):return((cx+x)*mm,(cy+z)*mm)
c.setStrokeColor(HexColor('#344b5d'));c.setLineWidth(.6)
c.roundRect((cx-100)*mm,(cy-55)*mm,200*mm,110*mm,5*mm,stroke=1,fill=0)
c.setDash(3,3);c.setStrokeColor(HexColor('#a0afb8'))
c.line(*point(-105,0),*point(105,0));c.line(*point(0,-60),*point(0,60));c.setDash()
txt(cx+101,cy+2,'X+',9);txt(cx+2,cy+59,'Z+',9)
for i,h in enumerate(holes,1):
 x,z,d=h['x_mm'],h['z_mm'],h['diameter_mm']
 c.setStrokeColor(HexColor('#1b3e56'));c.circle(*point(x,z),d/2*mm,fill=0,stroke=1)
 txt(cx+x+2,cy+z+2,str(i),6)
for x,z,w,h,r,label in [(-74,34,17,12,2,'舵机穿线'),(77,-6,10,12,2,'前端穿线'),(77,12,10,3,1,''),(77,-15,10,3,1,'')]:
 c.setFillColor(HexColor('#e1f4ed'));c.setStrokeColor(HexColor('#16836a'))
 c.roundRect(*point(x,z),w*mm,h*mm,r*mm,stroke=1,fill=1)
 if label:txt(cx+x,cy+z+h+3,label,7,False,'#16836a')
txt(49,163,'200 × 110 × 4；外轮廓 R5',11,True)
txt(49,31,'图形比例 1:1。打印时选择“实际大小 / 100%”，不要选择“适合页面”。',9)
txt(49,24,'孔号见下一页。穿线孔边缘轻微去毛刺；线束固定在静止底板下方，避开齿轮和剪叉。',9)
c.setStrokeColor(HexColor('#19354b'));c.setLineWidth(.8)
c.line(213*mm,167*mm,263*mm,167*mm);c.line(213*mm,165*mm,213*mm,169*mm);c.line(263*mm,165*mm,263*mm,169*mm)
txt(223,172,'50 mm 校验线',8)
c.showPage()
header(2,'孔位坐标与走线尺寸','圆孔数据取自最终原生零件；坐标与第一页一致。孔均贯穿 4 mm 底板。')
def usage(h):
 x,z,d=h['x_mm'],h['z_mm'],h['diameter_mm']
 if d==4.5:return'原四根支柱 / M4'
 if d==2.2:return'原摄像头支架 / M2'
 if x==65:return'前进止挡 / M3'
 if x in (7,61):return'内侧滑槽导轨 / M3'
 if x in (-80,-5):return'齿条导向压块 / M3'
 if x in (-35,-25):return'下固定铰支座 / M3'
 return'舵机支架 / M3'
for col in range(2):
 xx=16+col*137;y=174
 for dx,t in [(0,'孔号'),(16,'X'),(37,'Z'),(57,'直径'),(78,'用途')]:txt(xx+dx,y,t,9,True)
 for i,h in list(enumerate(holes,1))[col*12:(col+1)*12]:
  y-=9.5
  c.setStrokeColor(HexColor('#d6e0e6'));c.line(xx*mm,(y-2)*mm,(xx+127)*mm,(y-2)*mm)
  for dx,t in [(0,str(i)),(16,f"{h['x_mm']:g}"),(37,f"{h['z_mm']:g}"),(57,f"Ø{h['diameter_mm']:g}"),(78,usage(h))]:txt(xx+dx,y,t,8)
txt(16,43,'走线孔：舵机 X=-74…-57，Z=34…46，17×12，R2；前端 X=77…87，Z=-6…6，10×12，R2。',9)
txt(16,35,'扎带槽：X=77…87，Z=12…15 及 -15…-12，10×3，R1。舵机支架底座有对应贯通窗口。',9)
txt(16,27,'此图用于定位与检查；打印/加工以原生零件或同名 STL 为准。摄像头安装孔中心沿用原位置。',9)
txt(16,19,'布线建议：控制板 → 底板下方固定 → 就近穿线孔 → 舵机/摄像头；实际插头尺寸需现场核对。',9)
c.save()
with (out/'第二层板孔位.csv').open('w',encoding='utf-8-sig',newline='') as f:
 w=csv.writer(f);w.writerow(['孔号','X_mm','Z_mm','直径_mm','用途'])
 for i,h in enumerate(holes,1):w.writerow([i,h['x_mm'],h['z_mm'],h['diameter_mm'],usage(h)])
doc=fitz.open(pdf)
for i,p in enumerate(doc):p.get_pixmap(matrix=fitz.Matrix(1.5,1.5)).save(out/f'deck_guide_page_{i+1}.png')
print(pdf)
