"""Fade between recordings without text on the clean master."""
from pathlib import Path
from PIL import Image
import imageio_ffmpeg,cv2
out=Path(__file__).resolve().parents[2]/'analysis/delivery'
def prepare(n,mode,source):
    dest=out/f'fade{n}_{mode}.mp4'
    if dest.exists() and cv2.VideoCapture(str(dest)).get(7)==36:return dest.stem
    def still(clip,end):
        movie=cv2.VideoCapture(str(out/(clip+'.mp4')))
        if end:movie.set(1,movie.get(7)-1)
        ok,f=movie.read()
        assert ok,clip
        movie.release()
        return Image.fromarray(f[:,:,::-1])
    left=still(source,True)
    right=still(f'ward{n}_bed_0000' if mode=='bed' else '01_pharmacy',False)
    screen=Image.new('RGB',(1920,1080),(12,26,35))
    video=imageio_ffmpeg.write_frames(str(dest),(1920,1080),fps=30,macro_block_size=1,codec='libx264',quality=None,output_params=['-crf','16','-preset','veryfast'])
    video.send(None)
    for i in range(36):
        video.send(Image.blend(left if i<18 else right,screen,min(i+1,36-i)/18).tobytes())
    video.close()
    return dest.stem
