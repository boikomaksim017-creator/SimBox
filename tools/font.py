"""Generate the glyph metrics and coverage tables shipped with SimBox."""
from PIL import ImageFont
from pathlib import Path
import sys
font=ImageFont.truetype(sys.argv[1] if len(sys.argv)>1 else '/usr/share/fonts/truetype/open-sans/OpenSans-Semibold.ttf',32)
codes=list(range(32,127))+list(range(1040,1104))+[1025,1105,215,176,8470,183,8212,8592,8594,178,8595,8593,8722,10216,10217,179]
data=[]
for i,c in enumerate(codes):
 m,(x,y)=font.getmask2(chr(c),mode="L",anchor="ls")
 w,h=m.size
 data.extend([c%256,c//256,w,h,x+128,y+128,round(font.getlength(chr(c))*4)])
 assert w<=42 and h<=42
 data.extend(bytes(m))
path=Path(__file__).resolve().parents[1]/'src/glyphs.inc'
path.write_text('// Open Sans Semibold, glyph metrics and coverage. See assets/OpenSans-NOTICE.txt\nstatic const byte glyphs[]={\n'+''.join(','.join(map(str,data[i:i+48]))+',\n' for i in range(0,len(data),48))+'};\n')
