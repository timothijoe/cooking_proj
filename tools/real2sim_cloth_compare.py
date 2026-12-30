"""Compare archived RGB, previous textile RGB and offline Cycles RGB at 960x540."""
import argparse
import json
from pathlib import Path

import cv2 as cv
import numpy as np
from scipy.spatial import cKDTree


def gray(a):
    return cv.cvtColor(a, cv.COLOR_BGR2GRAY)


def boundary(a, roi, xmax):
    mask = ((gray(a) < 85) & roi).astype('uint8')
    mask[:,int(xmax)+1:] = 0  # Disconnect the wrist cable before tracing.
    mask = cv.morphologyEx(mask, cv.MORPH_CLOSE, np.ones((5,5), 'uint8'))
    contours = cv.findContours(mask, cv.RETR_EXTERNAL, cv.CHAIN_APPROX_NONE)[0]
    xy = max(contours, key=cv.contourArea)[:,0]
    return xy[xy[:,0] < xmax-2]


def distance(a,b):
    return float(np.mean([cKDTree(a).query(b)[0].mean(), cKDTree(b).query(a)[0].mean()]))


def develop(raw, real, inside):
    # Per-view two-point color response. Only six scalar reference statistics.
    x = np.arange(256)
    lut = []
    for a,b in zip(cv.split(raw),cv.split(real)):
        black = np.median(a[inside])
        ref = np.median(b[inside])
        white = np.percentile(a,95)
        bright = np.percentile(b,95)
        lut.append(np.interp(x,[0,black,white,255],[0,ref,bright,255]))
    lut = np.uint8(np.round(np.array(lut).T)).reshape(256,1,3)
    # Optical softness and a weak local contrast response for the knit.
    rgb = cv.LUT(raw,lut).astype('float32')
    detail = rgb - cv.GaussianBlur(rgb,(0,0),5)
    rgb += .48 * np.clip(detail,-11,11) * np.clip((90-rgb)/25,0,1)
    return cv.GaussianBlur(np.uint8(np.clip(rgb,0,255)),(3,3),.42), lut


def panel(images, key):
    h,w = images[0].shape[:2]
    row = np.full((h+40,3*w,3), (36,30,26),np.uint8)
    for j,(a,title) in enumerate(zip(images,['Real','Previous','Updated'])):
        row[40:,j*w:(j+1)*w] = a
        cv.putText(row,key+'   /   '+title,(j*w+14,27),cv.FONT_HERSHEY_SIMPLEX,.63,
                   (174,231,134) if j==2 else (249,243,238),1,cv.LINE_AA)
    return row


def compare(src):
    out = src/'cloth'
    rows, close, metrics = [], [], {}
    for i in range(1,6):
        key = f'Cam{i}'
        real = cv.imread(str(src/f'{key}_real.jpg'))
        before = cv.imread(str(src/'textile'/f'{key}_sim.png'))
        raw = cv.resize(cv.imread(str(out/f'{key}_raw.png')),(960,540),interpolation=cv.INTER_AREA)
        with np.load(src/'textile'/f'{key}.npz') as data:
            mask = cv.resize(data['mask'].astype('uint8'),(960,540))
        inside = cv.erode(mask,np.ones((11,11),'uint8'))>0
        roi = cv.dilate(mask,np.ones((41,41),'uint8'))>0
        after,lut = develop(raw,real,inside)
        cv.imwrite(str(out/f'{key}_sim.png'),after)
        images = [real,before,after]
        x,y,w,h = cv.boundingRect(mask)
        curves = [boundary(a,roi,x+.62*w) for a in images]
        metrics[key] = dict(fit_geometry=i!=5,
                            contour_px=[distance(curves[0],c) for c in curves[1:]],
                            interior_mae=[float(cv.absdiff(gray(real),gray(a))[inside].mean()) for a in images[1:]])
        print(key,metrics[key])
        np.save(out/f'{key}_response.npy',np.uint8(lut))
        cv.imwrite(str(out/f'{key}_compare.png'),panel(images,key))
        rows.append(panel([cv.resize(a,(512,288),interpolation=cv.INTER_AREA) for a in images],key))
        if i in [3,4]:
            close.append(panel([a[:414,520:] for a in images],key))
    cv.imwrite(str(out/'five.jpg'),np.vstack(rows),[cv.IMWRITE_JPEG_QUALITY,96])
    cv.imwrite(str(out/'detail.png'),np.vstack(close))
    (out/'comparison.json').write_text(json.dumps(metrics,indent=2))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('scene',type=Path)
    compare(parser.parse_args().scene)
