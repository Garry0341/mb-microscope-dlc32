"""Local calibration service. Browsers own the two USB ports."""
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import binascii
import json
from pathlib import Path
import re
from threading import Lock
import webbrowser
import numpy as np
from calibrate import choose, profile

host = '127.0.0.1:8765'
lock = Lock()
packet = re.compile('[0-9A-F]{30}')
ODR = 3200
GRAVITY = 9806.65


def decode(lines, seconds=3):
    if not isinstance(lines, list) or not seconds*ODR*.9 <= len(lines) <= 90*ODR*1.1:
        raise ValueError('有效采样长度不符')
    samples = np.empty((len(lines), 4))
    for i, line in enumerate(lines):
        if (not isinstance(line, str) or not packet.fullmatch(line) or
                int(line[:6], 16) != i or binascii.crc_hqx(line[:26].encode('ascii'), 65535) != int(line[26:], 16)):
            raise ValueError(f'帧 {i} 丢失或损坏')
        samples[i, 0] = int(line[6:14], 16) * 1e-6
        for j in range(3):
            value = int(line[14+4*j:18+4*j], 16)
            samples[i, j+1] = (value ^ 0x8000) - 0x8000
    t = samples[:, 0]
    if t[-1]-t[0] < seconds or (np.diff(t)<=0).any() or not .9*ODR <= (len(t)-1)/(t[-1]-t[0]) <= 1.1*ODR:
        raise ValueError('采样时钟异常')
    # FIFO read timestamps include USB batching. Sensor itself clocks at a fixed ODR.
    regular = np.linspace(t[0], t[-1], len(t))
    if np.max(abs(t-regular)) > 32/(.9*ODR):
        raise ValueError('采样时钟漂移或积压过大')
    samples[:, 0] = regular-t[0]
    if np.max(np.abs(samples[:, 1:])) >= 4094:
        raise ValueError('ADXL345 加速度超量程')
    samples[:, 1:] *= GRAVITY/256
    return samples


def stationary(samples):
    # Gross wiring/sensor sanity check, not a precision gravity calibration.
    xyz = samples[(samples[:,0] >= .05) & (samples[:,0] < .45),1:]/GRAVITY
    norm = float(np.linalg.norm(xyz.mean(axis=0)))
    if not .6 <= norm <= 1.4:
        raise ValueError('重力读数异常，请检查安装方向、供电、SPI 或模块型号')
    if not np.ptp(xyz,axis=0).any():
        raise ValueError('读数完全不变，请检查传感器数据是否刷新')
    return dict(hz=round((len(samples)-1)/float(samples[-1,0]),1), g=round(norm,3),
                noise_mg=[round(float(n),2) for n in xyz.std(axis=0)*1000], count=len(samples))


def fit(data):
    results = []
    for axis in ('X','Y'):
        samples = decode(data[axis])
        diagnostics = stationary(samples)
        if np.std(samples[samples[:,0]>.75,1:],axis=0).max() < 2*max(diagnostics['noise_mg'])*GRAVITY/1000:
            raise ValueError(axis+' 轴激励不足，请检查安装和静止噪声')
        result = choose([(axis,samples)])
        if not data['low']-2 <= result['peaks_hz'][0] <= data['high']+2:
            raise ValueError(axis+' 轴峰值在激励区间外，请扩大范围复测')
        result['sensor'] = diagnostics
        results.append(result)
    return profile(*results)


class Handler(BaseHTTPRequestHandler):
    def send_data(self, status, mime, body):
        self.send_response(status)
        self.send_header('Content-Type',mime+'; charset=utf-8')
        self.send_header('Content-Length',str(len(body)))
        self.send_header('Cache-Control','no-store')
        self.send_header('X-Frame-Options','DENY')
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        if self.headers.get('Host') != host or self.path != '/':
            return self.send_error(404)
        self.send_data(200,'text/html',Path(__file__).with_name('web').joinpath('scope.html').read_bytes())

    def do_POST(self):
        if self.headers.get('Origin') != 'http://'+host or self.headers.get('Host') != host or self.path not in ('/fit','/check'):
            return self.send_error(403)
        if not lock.acquire(False):
            return self.send_error(409)
        try:
            size = int(self.headers.get('Content-Length',0))
            if not 0 < size < 28000000:
                raise ValueError('数据大小异常')
            data = json.loads(self.rfile.read(size))
            result = stationary(decode(data,.5)) if self.path=='/check' else fit(data)
            self.send_data(200,'application/json',json.dumps(result,allow_nan=False).encode())
        except (ValueError, TypeError, ArithmeticError, KeyError) as exc:
            self.send_data(422,'application/json',json.dumps({'error':str(exc)}).encode())
        finally:
            lock.release()


if __name__ == '__main__':
    with ThreadingHTTPServer(('127.0.0.1',8765), Handler) as srv:
        print('http://'+host, flush=True)
        webbrowser.open('http://'+host)
        srv.serve_forever()
