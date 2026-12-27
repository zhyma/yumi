import numpy as np
from scipy.spatial.transform import Rotation


def fk(q,a,geom):
    R=np.tile(np.eye(3),(len(q),1,1))
    p=np.zeros((len(q),3))
    for k,j in enumerate([0,1,6,2,3,4,5,-1]):
        g=geom[a,k]
        p+=R@g[:3]
        R=R@g[3:].reshape(3,3)
        if j>=0:R=R@Rotation.from_euler('z',q[:,j],degrees=True).as_matrix()
    return p*1000
