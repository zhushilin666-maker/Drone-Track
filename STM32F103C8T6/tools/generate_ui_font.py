from pathlib import Path
from PIL import Image, ImageFont, ImageDraw
import re
c=Path(__file__).resolve().parents[1]
text=(c/'Core/Src/controller.c').read_text('utf-8')
chars=sorted(set(chr(i) for i in range(32,127))|set(ch for ch in text if '\u4e00'<=ch<='\u9fff'),key=ord)
font=ImageFont.truetype('C:/Windows/Fonts/msyh.ttc',14)
ascii_font=ImageFont.truetype('C:/Windows/Fonts/consola.ttf',14)
rows=[]
preview=Image.new('RGB',(128,64),'black');d=ImageDraw.Draw(preview)
for ch in chars:
 im=Image.new('1',(16,16));draw=ImageDraw.Draw(im);f=ascii_font if ord(ch)<128 else font
 box=draw.textbbox((0,0),ch,font=f);w=8 if ord(ch)<128 else 16
 draw.text(((w-(box[2]-box[0]))//2-box[0],(16-(box[3]-box[1]))//2-box[1]),ch,font=f,fill=1)
 bits=[sum((1<<bit) if im.getpixel((x,page*8+bit)) else 0 for bit in range(8)) for page in range(2) for x in range(16)]
 rows.append('{'+','.join(str(b) for b in bits)+'}')
(c/'Core/Inc/ui_font.h').write_text('/* Generated subset: Microsoft YaHei 14px; page-packed 16x16, ASCII 8x16. */\n#ifndef UI_FONT_H\n#define UI_FONT_H\n#include <stdint.h>\n#define UI_FONT_COUNT '+str(len(chars))+'\nstatic const uint16_t ui_font_codes[]={'+','.join(str(ord(ch)) for ch in chars)+'};\nstatic const uint8_t ui_font_bits[][32]={\n'+',\n'.join(rows)+'\n};\n#endif\n','utf-8')
# preview with the exact firmware bitmaps
lut=dict(zip(chars,rows))
lines=['云台 CAN在线','俯仰+0 水平+0','变焦 禁用','激光关 镜组就绪']
for row,line in enumerate(lines):
 x=0
 for ch in line:
  idx=chars.index(ch);bits=list(map(int,rows[idx][1:-1].split(',')));w=8 if ord(ch)<128 else 16
  for px in range(w):
   for y in range(16):
    if x+px<128 and bits[(y//8)*16+px]&(1<<(y%8)):preview.putpixel((x+px,row*16+y),(255,255,255))
  x+=w
(c/'Output').mkdir(exist_ok=True);preview.resize((768,384),Image.Resampling.NEAREST).save(c/'Output/oled_home_preview.png')
print('Font glyphs:',len(chars))

