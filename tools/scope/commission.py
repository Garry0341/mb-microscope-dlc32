"""Interactive Windows setup. No hardware action on import, no automatic motion."""
from pathlib import Path
import binascii
import hashlib
import subprocess
import sys
import time
import datetime
from serial import Serial, SerialException
from serial.tools.list_ports import comports

ROOT=Path(__file__).resolve().parent
PART='a67752ec6219ff63f32ee2416bfa0005ed34d0e6dba59a36eba21f6c666319c5'
OTA='f94c5d786a7a8fab06ac5d10e33bf37711a6697636dc037559ea19cc410a17f0'
def digest(buf):
    return hashlib.sha256(buf).hexdigest()

def check_backup(buf,dlc):
    if len(buf)!=8388608:
        raise ValueError('需要 8 MB Flash，已停止')
    if dlc and (digest(buf[0x8000:0x8c00])!=PART or digest(buf[0xe000:0x10000])!=OTA):
        raise ValueError('当前分区或 OTA 标记与已知主板不匹配。保留备份，未写入。')

def confirm(word):
    if input('输入 '+word+' 继续，直接回车取消 > ').strip()!=word:
        raise SystemExit('已取消')

def flash(port,dlc):
    chip,file,offset=('esp32','DLC32-app-0x10000.bin','0x10000') if dlc else ('esp32s3','ESP32S3-ADXL345.bin','0x0')
    image=ROOT/file
    if digest(image.read_bytes())+'  '+file not in (ROOT/'SHA256.txt').read_text().splitlines():
        raise ValueError('镜像校验失败')
    print(chip,port,file,offset)
    print('只接目标板。即将复位并备份全部 Flash。请勿在中途换板或插拔。')
    confirm('BACKUP')
    folder=ROOT/'backups'
    folder.mkdir(exist_ok=True)
    backup=folder/(chip+'-'+port+'-'+datetime.datetime.now().strftime('%Y%m%d-%H%M%S-%f')+'.bin')
    cmd=[sys.executable,'-m','esptool','--chip',chip,'--port',port,'--baud','460800']
    subprocess.run(cmd+['read_flash','0','ALL',str(backup)],check=True)
    print('备份位于',backup,'，可能包含网络密码，请勿分享。')
    check_backup(backup.read_bytes(),dlc)
    print('写入 DLC32 应用，保留现有文件系统和配置。' if dlc else '仅用于专用 S3 N8 测振板，会替换引导、分区及应用。')
    confirm('WRITE')
    subprocess.run(cmd+['write_flash',offset,str(image)],check=True)
    print('写入完成。断电再接 USB 检查启动。')

def response(s):
    lines=[]
    end=time.monotonic()+8
    while time.monotonic()<end:
        line=s.readline().decode(errors='replace').strip()
        if not line:continue
        if line=='ok':return lines
        if line.startswith('error:'):raise ValueError(line)
        lines.append(line)
    raise TimeoutError('等待主板应答超时，先核实状态，未自动重试')

def query(s,cmd):
    s.write(cmd.encode('ascii')+b'\n')
    return response(s)

def xsend(s,data):
    # FluidNC xmodemReceive() requests CRC16 mode with one C.
    if s.read(1)!=b'C':
        raise ValueError('未收到 XMODEM 握手，请重启主板，检查终端及端口')
    for index,pos in enumerate(range(0,len(data),128),1):
        buf=data[pos:pos+128].ljust(128,b'\x1a')
        frame=bytes((1,index,255-index))+buf+binascii.crc_hqx(buf,0).to_bytes(2,'big')
        s.write(frame)
        if s.read(1)!=b'\x06':
            s.write(b'\x18\x18')
            raise ValueError('配置传输失败，未切换启动文件')
    s.write(b'\x04')
    if s.read(1)!=b'\x06':raise ValueError('未收到文件结束确认')
    response(s)

def configure(s,data):
    if not any(line.startswith('MS,') for line in query(s,'$MS')):
        raise ValueError('请先确认已刷入显微观察台固件')
    name='stage-'+digest(data)[:10]+'.yaml'
    current=query(s,'$Config/Filename')
    print('原配置',current)
    if any(name in line for line in current):
        print('已经选中同名配置，未改动')
        return
    s.write(('$XR='+name+'\n').encode())
    xsend(s,data)
    query(s,'$Config/Filename='+name)
    if not any(name in line for line in query(s,'$Config/Filename')):
        raise ValueError('启动文件回读不一致，请核查配置')
    print('已选择',name,'，断电重启后检查触屏与限位。')

def main():
    print('设备准备  |  仅接 USB，断开电机与灯电源，支撑 Z，关闭其他串口程序。')
    op=input('1  升级 DLC32\n2  写入 ESP32-S3 N8 测振板\n3  安装 scope-stage.yaml\n4  检查限位\n5  恢复原空板配置\n请选择 > ').strip()
    if op not in ('1','2','3','4','5'):return
    ports={p.device.upper():p.description for p in comports()}
    for k,v in ports.items():print(k,v)
    port=input('输入目标端口全名，例如 COM23 > ').strip().upper()
    if port not in ports:raise ValueError('未找到此端口')
    if op in ('1','2'):
        flash(port,op=='1')
        return
    if op=='3':
        data=(ROOT/'scope-stage.yaml').read_bytes()
        if not data.startswith(b'name: MB Microscope Stage') or len(data)>16384:
            raise ValueError('请使用本包配置生成器')
    print('即将打开 DLC32 串口，可能复位。')
    confirm({'3':'CONFIG','4':'LIMITS','5':'BENCH'}[op])
    with Serial(port,115200,timeout=4,write_timeout=4) as s:
        time.sleep(3)
        s.reset_input_buffer()
        if op=='3':
            configure(s,data)
        elif op=='4':
            print('按下和松开 X、Y，核对左列正限位 y、右列负限位 x。按 Ctrl+C 退出。')
            s.write(b'$Limits\n')
            try:
                while True:
                    line=s.readline().decode(errors='replace').rstrip()
                    if not line:raise TimeoutError('限位状态超时')
                    print(line)
                    if line.startswith('error:') or line=='ok':break
            except KeyboardInterrupt:
                s.write(b'!')
                response(s)
        else:
            if not any('dlc32-microscope.yaml' in l for l in query(s,'$LocalFS/List')):
                raise ValueError('未找到原空板配置文件，未切换')
            query(s,'$Config/Filename=dlc32-microscope.yaml')
            print('请重新上电。该项只恢复配置文件选择，保留运动参数。')

if __name__=='__main__':
    try:main()
    except (SerialException,OSError,ValueError,subprocess.CalledProcessError) as exc:
        sys.exit('操作停止。本次结果请核对上方记录。'+str(exc))
