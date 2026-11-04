from pathlib import Path
import cv2
import json
import numpy as np
root=Path('/mnt/c/Users/A/Documents/ChatGPT/大四毕设/output/physical_trial03')
frames=[]
for p in sorted((root/'approach/images').glob('*.png')):
    img=cv2.imread(str(p));hsv=cv2.cvtColor(img,cv2.COLOR_BGR2HSV)
    mask=cv2.inRange(hsv,np.array([0,90,70]),np.array([30,255,255]))
    frames.append({'file':p.name,'orange_pixels':int(cv2.countNonZero(mask))})
visible=[v for v in frames if v['orange_pixels']>=30]
result={'frames':len(frames),'last_frame':frames[-1],'last_frame_with_30_orange_pixels':visible[-1] if visible else None,
        'note':'HSV color visibility diagnostic only; not the full detector shape/depth acceptance test.'}
(root/'image_visibility.json').write_text(json.dumps(result,indent=2)+'\n')
print(json.dumps(result,indent=2))
