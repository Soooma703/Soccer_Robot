import csv, json, math, subprocess, sys
from PIL import Image, ImageDraw, ImageFont
tr, ev, out = sys.argv[1:4]; T1 = float(sys.argv[4])
rows = [r for r in csv.DictReader(open(tr)) if float(r['t']) <= T1]
evs = [json.loads(l) for l in open(ev)]
goals = [e for e in evs if e['ev'] == 'goal']
W, H, S, M = 1280, 840, 52, 68   # px per m, margin
def P(x, y): return (W/2 + x*S, H/2 - y*S)
try: F = ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf', 22)
except Exception: F = ImageFont.load_default()
field = Image.new('RGB', (W, H), (34, 120, 40)); d = ImageDraw.Draw(field)
L, Wd = 11, 7
def line(a, b): d.line([P(*a), P(*b)], fill='white', width=3)
for a, b in [((-L,-Wd),(L,-Wd)),((L,-Wd),(L,Wd)),((L,Wd),(-L,Wd)),((-L,Wd),(-L,-Wd)),((0,-Wd),(0,Wd))]: line(a, b)
x0, y0 = P(-2, 2); x1, y1 = P(2, -2); d.ellipse([x0, y0, x1, y1], outline='white', width=3)
for s in (-1, 1):
    for (w, dd) in ((3.25, 2.25), (1.95, 0.75)):
        line((s*L, -w), (s*(L-dd), -w)); line((s*(L-dd), -w), (s*(L-dd), w)); line((s*(L-dd), w), (s*L, w))
    gx = s*L; d.rectangle([min(P(gx,1)[0],P(gx+s*0.6,-1)[0]), P(0,1)[1], max(P(gx,1)[0],P(gx+s*0.6,-1)[0]), P(0,-1)[1]], outline=(220,220,220), width=3)
p = subprocess.Popen(['ffmpeg','-loglevel','error','-y','-f','rawvideo','-pix_fmt','rgb24','-s',f'{W}x{H}','-r','10','-i','-','-pix_fmt','yuv420p','-vcodec','libx264','-crf','23',out], stdin=subprocess.PIPE)
trail = []
for r in rows:
    t = float(r['t']); im = field.copy(); g = ImageDraw.Draw(im)
    bx, by = float(r['bx']), float(r['by']); trail = (trail + [(bx, by)])[-15:]
    if len(trail) > 1: g.line([P(*q) for q in trail], fill=(255, 230, 120), width=2)
    for team, col, disc in (('b', (40, 110, 255), (30, 220, 60)), ('m', (230, 40, 200), (255, 140, 0))):
        for i in range(1, 6):
            x, y, yaw = float(r[f'{team}{i}_x']), float(r[f'{team}{i}_y']), float(r[f'{team}{i}_yaw'])
            cx, cy = P(x, y); R = 0.26*S
            g.ellipse([cx-R, cy-R, cx+R, cy+R], fill=col, outline='black', width=2)
            g.ellipse([cx-R*0.45, cy-R*0.45, cx+R*0.45, cy+R*0.45], fill=disc)
            g.line([cx, cy, cx+math.cos(yaw)*R*1.5, cy-math.sin(yaw)*R*1.5], fill='white', width=4)
    cx, cy = P(bx, by); R = 0.11*S*1.4
    g.ellipse([cx-R, cy-R, cx+R, cy+R], fill=(255, 200, 0), outline='black', width=2)
    sc = [0, 0]
    for e in goals:
        if e['t'] <= t: sc = e['score']
    sb, sm = sc
    g.rectangle([0, 0, W, 34], fill=(0, 0, 0))
    g.text((12, 2), f'{t:5.1f}s    BLUE Ver2 (green dot)  {sb} - {sm}  Ver1 (orange dot) MAGENTA     white line = mouth direction', fill='white', font=F)
    p.stdin.write(im.tobytes())
p.stdin.close(); p.wait()
