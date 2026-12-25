import sys,glob
from PIL import Image
for p in glob.glob(sys.argv[1]+'/*_*.png'):
    im=Image.open(p).convert('RGBA').convert('RGBa').resize((256,256),Image.LANCZOS).convert('RGBA'); im.save(p[:-3]+'webp',quality=92,method=6)
