from maix import i2c, pinmap, sys, err, time
import os, fcntl, struct
print('LINK DIAGNOSTIC I2C6 A1/SCL A0/SDA', flush=True)
print('device_id=', sys.device_id(), 'device_name=', sys.device_name(), flush=True)
for p,f in [('A1','I2C6_SCL'),('A0','I2C6_SDA')]:
    print('pinmap',p,f,pinmap.set_pin_function(p,f),flush=True)
bus=i2c.I2C(6,i2c.Mode.MASTER,freq=100000)
fd=os.open('/dev/i2c-6',os.O_RDWR)
fcntl.ioctl(fd,0x0703,0x12)
for n in range(30):
    frame=bytearray(b'\xAA\x55'+struct.pack('<BhhBI',0,0,0,0,int(time.ticks_ms()) & 0xffffffff))
    checksum=0
    for x in frame: checksum ^= x
    frame.append(checksum)
    try:
        if n%2==0:
            count=bus.writeto(0x12,bytes(frame))
            print('MAIX',n,'wrote',count,'of',len(frame),flush=True)
        else:
            count=os.write(fd,bytes(frame))
            print('LINUX',n,'wrote',count,'of',len(frame),flush=True)
    except Exception as ex:
        print('LINK ERROR',n,repr(ex),'errno=',getattr(ex,'errno',None),flush=True)
    time.sleep_ms(300)
os.close(fd)
print('LINK DIAGNOSTIC COMPLETE',flush=True)
