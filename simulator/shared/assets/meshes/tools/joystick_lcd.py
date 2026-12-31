# The transmitter LCD in flight, dot for dot: text of update_display() drawn with the firmware's own font (M5GFX Font2)
# 飛行中の送信機の液晶。update_display() の文字を、ファームウェアと同じ書体（M5GFX の Font2）で 1 点ずつ描く
# usage: joystick_lcd.py OUT.png      source / 出典: firmware/controller/main/main.cpp update_display()
# Run `sf build controller` once first: the build downloads M5GFX, which holds the font. Needs Pillow.
# 先に一度 `sf build controller` を実行しておく（書体を含む M5GFX はビルドのときに取得される）。Pillow が要る。
import re,sys
from pathlib import Path
from PIL import Image
FW=str(Path(__file__).resolve().parents[5]/'firmware'/'controller')+'/'
src=open(FW+'managed_components/m5stack__m5gfx/src/lgfx/Fonts/Font16.h').read()
src=re.sub(r'#ifdef TFT_ESPI_GRAVE_IS_DEGREE(.*?)#else.*?#endif',r'\1',src,flags=re.S); src=re.sub(r'#ifdef TFT_ESPI_FONT2_DOLLAR(.*?)#else.*?#endif',r'\1',src,flags=re.S); src=re.sub(r'//[^\n]*','',src)
def nums(s): return [int(x,0) for x in re.findall(r'0x[0-9A-Fa-f]+|\d+',s)]
WID=nums(re.search(r'widtbl_f16\[96\]\s*=\s*\{(.*?)\}',src,re.S)[1]); assert len(WID)==96
GL={int(k,16):nums(b) for k,b in re.findall(r'chr_f16_([0-9A-F]{2})\[\d+\]\s*=\s*\{(.*?)\}',src,re.S)}
main=open(FW+'main/main.cpp').read(); body=main[main.index('static void update_display(void)\n{'):]; body=body[:body.index('\n}\n')]
# (format in the firmware, values). MODE 3 by the developer's choice; CH, ID and Freq are the firmware defaults (50 Hz = 20 ms frame); MAC and BAT differ per unit: examples
# 書式はファームウェアのもの。MODE は 3（開発者の指定）。CH・ID・Freq は既定値（20 ms ごとの送信 = 50 Hz）。MAC と BAT は機体ごとに違うので例
ROWS=[('MAC ADR %02X:%02X    ',(0xA1,0xB2)),('BAT 1:%4.1f 2:%4.1f',(4.1,4.1)),('MODE: %d        ',(3,)),('CH: %02d ID: %d  ',(1,0)),('-Pos HOLD-  ',()),('-STABILIZE-',()),('Freq:%4d M    ',(50,))]
assert 'line_height = 17' in body and '(StickMode == 2) ? SF_GREEN : SF_YELLOW' in body and not re.search(r'define\s+TDMA_DEVICE_ID\s',main)
im=Image.new('RGB',(128,128),(0,0,0)); px=im.load(); COL=(255,255,0)   # stick mode 3 is yellow / モード 3 は黄
for r,(f,v) in enumerate(ROWS):
    assert f'"{f}"' in body,('not in the firmware',f); x,y0=4,2+17*r; s=(f%v).rstrip()
    for c in s:
        g=GL[ord(c)]; w=WID[ord(c)-32]; n=len(g)//16; assert x+w<=129,('runs off the screen',s)
        for j in range(16):
            for i in range(min(w,8*n)):
                if g[j*n+i//8]>>(7-i%8)&1 and y0+j<128: px[x+i,y0+j]=COL
        x+=w
    print(repr(s),'ends at',x)
im.resize((1024,1024),Image.NEAREST).save(sys.argv[1])
