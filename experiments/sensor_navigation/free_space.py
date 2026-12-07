"""Conservative voxel resampling of measured mapper free space into the VIO frame."""
import itertools
import numpy as np

def resample_observed_free(points,r,translation,center,resolution=.05,max_cells=1200000,padding=.006):
    p=np.asarray(points,float).reshape(-1,3);p=p[np.isfinite(p).all(axis=1)]
    if not len(p):return np.empty((0,3),np.float32)
    source=np.unique(np.floor(p/resolution).astype(np.int64),axis=0)
    lo=source.min(axis=0);size=source.max(axis=0)-lo+1
    stride=np.array([size[1]*size[2],size[2],1],np.int64)
    keys=np.sort((source-lo)@stride)
    world=p@r.T+translation
    lower=np.maximum(np.floor(world.min(axis=0)/resolution).astype(int)-1,np.floor((center-np.array([4.5,4.5,1.]))/resolution).astype(int))
    upper=np.minimum(np.floor(world.max(axis=0)/resolution).astype(int)+1,np.floor((center+np.array([4.5,4.5,1.]))/resolution).astype(int))
    shape=upper-lower+1
    if np.any(shape<=0):return np.empty((0,3),np.float32)
    if np.prod(shape)>max_cells:raise ValueError('observed-free ROI exceeds bounded resampling budget')
    ids=np.indices(tuple(shape),dtype=np.int32).reshape(3,-1).T+lower
    centers=(ids+.5)*resolution;keep=np.ones(len(ids),bool)
    for signs in itertools.product([-1.,1.],repeat=3):
        active=np.flatnonzero(keep)
        corners=centers[active]+np.array(signs)*(resolution*.5+padding-1e-7)
        cell=np.floor(((corners-translation)@r)/resolution).astype(np.int64)-lo
        valid=np.all((cell>=0)&(cell<size),axis=1);candidate=cell@stride
        positions=np.searchsorted(keys,candidate);safe=np.minimum(positions,len(keys)-1)
        keep[active]=valid&(positions<len(keys))&(keys[safe]==candidate)
    return centers[keep].astype(np.float32)
