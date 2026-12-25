"""ADXL345 simulated frame and fitting regression, no ports opened."""
import server
import math,binascii
import numpy as np
def pack(i,x,y=0,z=256):
    s=f'{i:06X}{round(i*1e6/3200):08X}{x&65535:04X}{y&65535:04X}{z&65535:04X}'
    return s+f'{binascii.crc_hqx(s.encode(),65535):04X}'

def sample(f):
    rng=np.random.default_rng(10)
    noise=rng.integers(-1,2,(22400,3))*2
    return [pack(i,x+(round(30*math.sin(2*math.pi*f*i/3200))*2 if i>2500 else 0),y,256+z)
            for i,(x,y,z) in enumerate(noise)]

if __name__=='__main__':
    data=dict(X=sample(46),Y=sample(32),low=15,high=80)
    p=server.fit(data)
    for k,f in [('x',46),('y',32)]:
        print(k, p[k]['peaks_hz'],p[k]['sensor'])
        assert abs(p[k]['peaks_hz'][0]-f)<2
    frames=data['X']
    for bad in [frames[1:],frames[:-1]+['0'*30],frames[:-1]+[pack(len(frames)-1,-4096)],
                [pack(i,0,0,0) for i in range(12000)],[pack(i,0) for i in range(12000)]]:
        try:server.stationary(server.decode(bad))
        except ValueError as e:print(e);continue
        raise AssertionError()
    print('ADXL345 fit and frame rejection OK')
