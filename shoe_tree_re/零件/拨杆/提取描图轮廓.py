import cv2,numpy as np,json,sys
im=cv2.imread(sys.argv[1]); g=cv2.cvtColor(im,cv2.COLOR_BGR2GRAY)
roi=g[560:1340,300:1080]
bw=cv2.adaptiveThreshold(roi,255,cv2.ADAPTIVE_THRESH_MEAN_C,cv2.THRESH_BINARY_INV,31,12)
bw=cv2.morphologyEx(bw,cv2.MORPH_CLOSE,np.ones((7,7),np.uint8))
# 填充内部：取外轮廓
cs,_=cv2.findContours(bw,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_NONE)
c=max(cs,key=cv2.contourArea); print('area',cv2.contourArea(c),len(c))
mask=np.zeros_like(bw); cv2.drawContours(mask,[c],-1,255,-1)
# 线中心：外轮廓向内腐蚀约半个线宽
mask=cv2.erode(mask,np.ones((3,3),np.uint8),iterations=2)
cs,_=cv2.findContours(mask,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_NONE); c=max(cs,key=cv2.contourArea)[:,0,:].astype(float)
c[:,0]+=300; c[:,1]+=560
x,y,w,h=cv2.boundingRect(c.astype(np.int32)); print('bbox',x,y,w,h)
json.dump(c.tolist(),open(sys.argv[2],'w'))
vis=im.copy(); cv2.polylines(vis,[c.astype(np.int32)],True,(0,0,255),3); cv2.imwrite(sys.argv[3],vis[500:1400,250:1150])
